/* ============================================================================
 *  Smart Parking Garage Gate System  -  FreeRTOS on TM4C123GH6PM
 *  CSE411 / CSE323  -  Spring 2026
 * ----------------------------------------------------------------------------
 *  Simple, readable build using ONLY the APIs from the project APIs guide:
 *      Tasks       : xTaskCreate, vTaskStartScheduler, vTaskDelay, pdMS_TO_TICKS
 *      Queues      : xQueueCreate, xQueueSend, xQueueReceive
 *      Semaphores  : xSemaphoreCreateBinary, xSemaphoreCreateMutex,
 *                    xSemaphoreGive, xSemaphoreTake
 *      Timing      : xTaskGetTickCount  (used to measure how long a button
 *                                        was held - tap vs manual hold)
 *      GPIO        : GPIO_PORTx_DATA_R / DIR_R / DEN_R / PUR_R registers
 *
 *  Pin map (from configuration sheet):
 *      PB0  white   Open  Limit
 *      PB1  blue    Security CLOSE
 *      PB3  yellow  Driver   CLOSE
 *      PB4  green   Security OPEN
 *      PB5  grey    Close Limit
 *      PB6  orange  Driver   OPEN
 *      PB7  purple  Obstacle
 *      PF1  Red    -> CLOSING
 *      PF3  Green  -> OPENING / REVERSING
 * ============================================================================ */

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "tm4c123gh6pm.h"
#include <stdint.h>
#include <stdbool.h>
#include "basic_io.h"

/* ---------- Pin masks ----------------------------------------------------- */
#define BTN_OPEN_LIMIT    (1U << 0)
#define BTN_SEC_CLOSE     (1U << 1)
#define BTN_DRV_CLOSE     (1U << 3)
#define BTN_SEC_OPEN      (1U << 4)
#define BTN_CLOSE_LIMIT   (1U << 5)
#define BTN_DRV_OPEN      (1U << 6)
#define BTN_OBSTACLE      (1U << 7)
#define BTN_MASK          (BTN_OPEN_LIMIT | BTN_SEC_CLOSE | BTN_DRV_CLOSE | \
                           BTN_SEC_OPEN | BTN_CLOSE_LIMIT | BTN_DRV_OPEN | \
                           BTN_OBSTACLE)

#define LED_RED           (1U << 1)
#define LED_GREEN         (1U << 3)

/* ---------- Timing -------------------------------------------------------- */
#define POLL_MS           20      /* button poll period                       */
#define TAP_MS            500     /* press shorter than this = auto tap       */
#define REVERSE_MS        500     /* obstacle reverse duration                */

/* ---------- States and Events -------------------------------------------- */
typedef enum {
    IDLE_CLOSED, IDLE_OPEN, OPENING, CLOSING, STOPPED_MIDWAY, REVERSING
} GateState_t;

typedef enum {
    EV_DRV_OPEN_PRESS,  EV_DRV_OPEN_REL,
    EV_DRV_CLOSE_PRESS, EV_DRV_CLOSE_REL,
    EV_SEC_OPEN_PRESS,  EV_SEC_OPEN_REL,
    EV_SEC_CLOSE_PRESS, EV_SEC_CLOSE_REL
} ButtonEvent_t;

/* ---------- RTOS objects -------------------------------------------------- */
QueueHandle_t      xButtonQueue;
SemaphoreHandle_t  xOpenLimitSem;
SemaphoreHandle_t  xCloseLimitSem;
SemaphoreHandle_t  xObstacleSem;
SemaphoreHandle_t  xGateMutex;

/* ---------- Shared state -------------------------------------------------- */
volatile GateState_t gState        = IDLE_CLOSED;
volatile bool        drvOpenHeld   = false;
volatile bool        drvCloseHeld  = false;
volatile bool        secOpenHeld   = false;
volatile bool        secCloseHeld  = false;
volatile TickType_t  pressTick     = 0;   /* tick of most recent press        */

/* ---------- Pretty-print helpers ----------------------------------------- */
static const char *NameOfState(GateState_t s) {
    switch (s) {
        case IDLE_CLOSED:    return "IDLE_CLOSED";
        case IDLE_OPEN:      return "IDLE_OPEN";
        case OPENING:        return "OPENING";
        case CLOSING:        return "CLOSING";
        case STOPPED_MIDWAY: return "STOPPED_MIDWAY";
        case REVERSING:      return "REVERSING";
    }
    return "?";
}

/* ---------- Mutex-protected state access (TC-20) ------------------------ */
static void SetState(GateState_t s) {
    xSemaphoreTake(xGateMutex, portMAX_DELAY);
    gState = s;
    xSemaphoreGive(xGateMutex);
    vPrintString("[GATE]   state -> ");
    vPrintString(NameOfState(s));
    vPrintString("\n");
}

static GateState_t GetState(void) {
    GateState_t s;
    xSemaphoreTake(xGateMutex, portMAX_DELAY);
    s = gState;
    xSemaphoreGive(xGateMutex);
    return s;
}

/* ============================================================
 *              Core decision logic - single place
 * ============================================================
 *  Called whenever a button is pressed or released. Looks at
 *  the four held flags and the current state, then decides
 *  the next state. Implements:
 *      - same-panel conflict (TC-15 / TC-16)
 *      - security priority   (TC-13 / TC-14)
 *      - manual vs auto      (TC-01..06)
 * ============================================================ */
static void Evaluate(void) {
    GateState_t st = GetState();

    /* 1. Same-panel conflict -> safe stop while moving (TC-15 / TC-16)    */
    bool drvConflict = drvOpenHeld && drvCloseHeld;
    bool secConflict = secOpenHeld && secCloseHeld;
    if (drvConflict || secConflict) {
        vPrintString("[GATE]   conflict (OPEN+CLOSE on same panel)\n");
        if (st == OPENING || st == CLOSING) SetState(STOPPED_MIDWAY);
        return;
    }

    /* 2. What does the system want?  Security wins over driver.          */
    bool wantOpen  = secOpenHeld  || (drvOpenHeld  && !secCloseHeld);
    bool wantClose = secCloseHeld || (drvCloseHeld && !secOpenHeld);

    if (wantOpen) {
        if (st == IDLE_CLOSED || st == STOPPED_MIDWAY || st == CLOSING) {
            SetState(OPENING);
        }
        return;
    }

    if (wantClose) {
        if (st == IDLE_OPEN || st == STOPPED_MIDWAY || st == OPENING) {
            SetState(CLOSING);
        }
        return;
    }

    /* 3. Nothing is held: manual hold released vs auto-mode tap          */
    if (st == OPENING || st == CLOSING) {
        TickType_t held = xTaskGetTickCount() - pressTick;
        if (held >= pdMS_TO_TICKS(TAP_MS)) {
            vPrintString("[GATE]   manual hold released -> stop\n");
            SetState(STOPPED_MIDWAY);
        } else {
            vPrintString("[GATE]   brief tap -> auto-mode keeps going\n");
        }
    }
}

/* ============================================================
 *                  Hardware initialisation
 * ============================================================ */
static void Hardware_Init(void) {
    /* Enable Port B and Port F clocks                                     */
    SYSCTL_RCGCGPIO_R |= (1U << 1) | (1U << 5);
    while ((SYSCTL_PRGPIO_R & ((1U << 1) | (1U << 5))) == 0) { }

    /* Port F: LED outputs                                                 */
    GPIO_PORTF_LOCK_R  = 0x4C4F434B;
    GPIO_PORTF_CR_R   |= (LED_RED | LED_GREEN);
    GPIO_PORTF_DIR_R  |= (LED_RED | LED_GREEN);
    GPIO_PORTF_DEN_R  |= (LED_RED | LED_GREEN);
    GPIO_PORTF_DATA_R &= ~(LED_RED | LED_GREEN);

    /* Port B: button inputs with internal pull-ups                        */
    GPIO_PORTB_DIR_R &= ~BTN_MASK;
    GPIO_PORTB_PUR_R |=  BTN_MASK;
    GPIO_PORTB_DEN_R |=  BTN_MASK;
}

/* ============================================================
 *           Task: INPUT  (priority 4)
 *  Polls Port B, debounces, then either:
 *    panel button -> sends event to xButtonQueue
 *    limit/obst   -> gives a binary semaphore
 * ============================================================ */
void vInputTask(void *pv) {
    (void)pv;
    uint8_t prev = BTN_MASK;     /* all buttons released (pull-up = high)  */

    vPrintString("[INPUT]  task running\n");

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));

        uint8_t cur = GPIO_PORTB_DATA_R & BTN_MASK;
        if (cur == prev) continue;

        /* simple debounce: confirm 5 ms later                              */
        vTaskDelay(pdMS_TO_TICKS(5));
        if ((GPIO_PORTB_DATA_R & BTN_MASK) != cur) continue;

        uint8_t edges = cur ^ prev;        /* bits that changed             */

        /* ---- Driver OPEN ---- */
        if (edges & BTN_DRV_OPEN) {
            ButtonEvent_t ev = (cur & BTN_DRV_OPEN) ? EV_DRV_OPEN_REL
                                                    : EV_DRV_OPEN_PRESS;
            vPrintString((cur & BTN_DRV_OPEN) ? "[INPUT]  DRV-OPEN release\n"
                                              : "[INPUT]  DRV-OPEN press\n");
            xQueueSend(xButtonQueue, &ev, 0);
        }
        /* ---- Driver CLOSE ---- */
        if (edges & BTN_DRV_CLOSE) {
            ButtonEvent_t ev = (cur & BTN_DRV_CLOSE) ? EV_DRV_CLOSE_REL
                                                     : EV_DRV_CLOSE_PRESS;
            vPrintString((cur & BTN_DRV_CLOSE) ? "[INPUT]  DRV-CLOSE release\n"
                                               : "[INPUT]  DRV-CLOSE press\n");
            xQueueSend(xButtonQueue, &ev, 0);
        }
        /* ---- Security OPEN ---- */
        if (edges & BTN_SEC_OPEN) {
            ButtonEvent_t ev = (cur & BTN_SEC_OPEN) ? EV_SEC_OPEN_REL
                                                    : EV_SEC_OPEN_PRESS;
            vPrintString((cur & BTN_SEC_OPEN) ? "[INPUT]  SEC-OPEN release\n"
                                              : "[INPUT]  SEC-OPEN press\n");
            xQueueSend(xButtonQueue, &ev, 0);
        }
        /* ---- Security CLOSE ---- */
        if (edges & BTN_SEC_CLOSE) {
            ButtonEvent_t ev = (cur & BTN_SEC_CLOSE) ? EV_SEC_CLOSE_REL
                                                    : EV_SEC_CLOSE_PRESS;
            vPrintString((cur & BTN_SEC_CLOSE) ? "[INPUT]  SEC-CLOSE release\n"
                                               : "[INPUT]  SEC-CLOSE press\n");
            xQueueSend(xButtonQueue, &ev, 0);
        }

        /* ---- Limits and obstacle: press edge only -> semaphore ----     */
        if ((edges & BTN_OPEN_LIMIT) && !(cur & BTN_OPEN_LIMIT)) {
            vPrintString("[INPUT]  LIM-OPEN  press -> give xOpenLimitSem\n");
            xSemaphoreGive(xOpenLimitSem);
        }
        if ((edges & BTN_CLOSE_LIMIT) && !(cur & BTN_CLOSE_LIMIT)) {
            vPrintString("[INPUT]  LIM-CLOSE press -> give xCloseLimitSem\n");
            xSemaphoreGive(xCloseLimitSem);
        }
        if ((edges & BTN_OBSTACLE) && !(cur & BTN_OBSTACLE)) {
            vPrintString("[INPUT]  OBSTACLE  press -> give xObstacleSem\n");
            xSemaphoreGive(xObstacleSem);
        }

        prev = cur;
    }
}

/* ============================================================
 *           Task: GATE CONTROL  (priority 3)
 *  Reads queue events, updates the four held flags, then calls
 *  Evaluate() to decide the next state.  Also polls the two
 *  limit semaphores every loop (TC-10 / TC-11 / TC-12).
 * ============================================================ */
void vGateControlTask(void *pv) {
    (void)pv;
    ButtonEvent_t ev;
    vPrintString("[GATE]   task running\n");

    for (;;) {
        /* Limit signals (non-blocking) */
        if (xSemaphoreTake(xOpenLimitSem, 0) == pdTRUE) {
            if (GetState() == OPENING) {
                vPrintString("[GATE]   open limit reached\n");
                SetState(IDLE_OPEN);
            } else {
                vPrintString("[GATE]   LIM-OPEN ignored (not OPENING) [TC-12]\n");
            }
        }
        if (xSemaphoreTake(xCloseLimitSem, 0) == pdTRUE) {
            if (GetState() == CLOSING) {
                vPrintString("[GATE]   close limit reached\n");
                SetState(IDLE_CLOSED);
            } else {
                vPrintString("[GATE]   LIM-CLOSE ignored (not CLOSING) [TC-12]\n");
            }
        }

        /* Wait briefly for a button event from the queue (TC-19) */
        if (xQueueReceive(xButtonQueue, &ev, pdMS_TO_TICKS(20)) != pdTRUE) {
            continue;
        }

        /* Update held flag and remember press time on press */
        switch (ev) {
            case EV_DRV_OPEN_PRESS:  drvOpenHeld  = true;  pressTick = xTaskGetTickCount(); break;
            case EV_DRV_OPEN_REL:    drvOpenHeld  = false; break;
            case EV_DRV_CLOSE_PRESS: drvCloseHeld = true;  pressTick = xTaskGetTickCount(); break;
            case EV_DRV_CLOSE_REL:   drvCloseHeld = false; break;
            case EV_SEC_OPEN_PRESS:  secOpenHeld  = true;  pressTick = xTaskGetTickCount(); break;
            case EV_SEC_OPEN_REL:    secOpenHeld  = false; break;
            case EV_SEC_CLOSE_PRESS: secCloseHeld = true;  pressTick = xTaskGetTickCount(); break;
            case EV_SEC_CLOSE_REL:   secCloseHeld = false; break;
        }

        Evaluate();
    }
}

/* ============================================================
 *           Task: SAFETY  (priority 5 - highest)
 *  Blocks on xObstacleSem.  Acts only if state is CLOSING:
 *      stop -> reverse 0.5 s -> STOPPED_MIDWAY
 *  Cancels held CLOSE flags so the gate doesn't re-close
 *  immediately (TC-08).
 * ============================================================ */
void vSafetyTask(void *pv) {
    (void)pv;
    vPrintString("[SAFETY] task running\n");

    for (;;) {
        if (xSemaphoreTake(xObstacleSem, portMAX_DELAY) != pdTRUE) continue;

        if (GetState() == CLOSING) {
            vPrintString("[SAFETY] obstacle while CLOSING -> reverse 0.5s [TC-07]\n");
            SetState(REVERSING);
            vTaskDelay(pdMS_TO_TICKS(REVERSE_MS));

            if (GetState() == REVERSING) {
                SetState(STOPPED_MIDWAY);
                /* TC-08: drop close holds so a held CLOSE button does not
                 *        immediately drive the gate back into CLOSING.   */
                drvCloseHeld = false;
                secCloseHeld = false;
                vPrintString("[SAFETY] cleared held CLOSE flags [TC-08]\n");
            }
        } else {
            vPrintString("[SAFETY] obstacle ignored (not closing) [TC-09]\n");
        }
    }
}

/* ============================================================
 *           Task: LED  (priority 3)
 *  Drives Red/Green LEDs from the current state.
 * ============================================================ */
void vLedTask(void *pv) {
    (void)pv;
    GateState_t prev = (GateState_t)0xFF;
    vPrintString("[LED]    task running\n");

    for (;;) {
        GateState_t s = GetState();
        if (s != prev) {
            if (s == OPENING || s == REVERSING) {
                GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~LED_RED) | LED_GREEN;
                vPrintString("[LED]    Green=ON  Red=OFF\n");
            } else if (s == CLOSING) {
                GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~LED_GREEN) | LED_RED;
                vPrintString("[LED]    Green=OFF Red=ON\n");
            } else {
                GPIO_PORTF_DATA_R &= ~(LED_RED | LED_GREEN);
                vPrintString("[LED]    Green=OFF Red=OFF\n");
            }
            prev = s;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ============================================================
 *           Task: STATUS  (priority 1 - low)
 *  Periodic snapshot to UART so the trace is easy to follow.
 * ============================================================ */
void vStatusTask(void *pv) {
    (void)pv;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        vPrintString("\n--- STATUS: ");
        vPrintString(NameOfState(GetState()));
        vPrintString(" ---\n\n");
    }
}

/* ============================================================
 *                            main
 * ============================================================ */
int main(void) {
    Hardware_Init();

    vPrintString("\n=== Smart Parking Gate System ===\n");
    vPrintString(" PB6=DRV-OPEN  PB3=DRV-CLOSE\n");
    vPrintString(" PB4=SEC-OPEN  PB1=SEC-CLOSE\n");
    vPrintString(" PB0=LIM-OPEN  PB5=LIM-CLOSE  PB7=OBSTACLE\n");
    vPrintString(" PF1=Red(CLOSING)  PF3=Green(OPENING)\n\n");

    xButtonQueue   = xQueueCreate(16, sizeof(ButtonEvent_t));
    xOpenLimitSem  = xSemaphoreCreateBinary();
    xCloseLimitSem = xSemaphoreCreateBinary();
    xObstacleSem   = xSemaphoreCreateBinary();
    xGateMutex     = xSemaphoreCreateMutex();

    if (!xButtonQueue || !xOpenLimitSem || !xCloseLimitSem ||
        !xObstacleSem || !xGateMutex) {
        vPrintString("ERROR: RTOS object creation failed\n");
        for (;;) { }
    }

    xTaskCreate(vSafetyTask,      "Safety", 256, NULL, 5, NULL);
    xTaskCreate(vInputTask,       "Input",  256, NULL, 4, NULL);
    xTaskCreate(vGateControlTask, "Gate",   384, NULL, 3, NULL);
    xTaskCreate(vLedTask,         "LED",    128, NULL, 3, NULL);
    xTaskCreate(vStatusTask,      "Status", 128, NULL, 1, NULL);

    vPrintString("Starting scheduler...\n\n");
    vTaskStartScheduler();

    for (;;) { }
}
