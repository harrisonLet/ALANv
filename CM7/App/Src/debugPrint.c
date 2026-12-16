#include "system.h"
#include "semphr.h"
#include <stdarg.h>

#define DEBUG_PRINT_BUFFER_SIZE 256

extern int _write(int file, char *ptr, int len);

static StaticSemaphore_t printMutexBuffer;
static SemaphoreHandle_t printMutex = NULL;
static char printBuffer[DEBUG_PRINT_BUFFER_SIZE]; // shared, only touched while holding printMutex

void debug_printf(const char *tag, const char *fmt, ...)
{
    bool locked = false;

    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        if (printMutex == NULL) {
            taskENTER_CRITICAL();
            if (printMutex == NULL) {
                printMutex = xSemaphoreCreateMutexStatic(&printMutexBuffer);
            }
            taskEXIT_CRITICAL();
        }
        locked = (xSemaphoreTake(printMutex, portMAX_DELAY) == pdTRUE);
    }

    int len = snprintf(printBuffer, sizeof(printBuffer), "%s ", tag);
    if (len < 0) len = 0;
    if (len < (int)sizeof(printBuffer)) {
        va_list args;
        va_start(args, fmt);
        int n = vsnprintf(printBuffer + len, sizeof(printBuffer) - len, fmt, args);
        va_end(args);
        if (n > 0) len += n;
    }
    if (len > (int)sizeof(printBuffer) - 1) len = sizeof(printBuffer) - 1; // truncated

    _write(1, printBuffer, len);

    if (locked) {
        xSemaphoreGive(printMutex);
    }
}
