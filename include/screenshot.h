#ifndef SCREENSHOT_H
#define SCREENSHOT_H

#include <Arduino.h>

// Отладочная выгрузка текущего кадра по USB Serial.
// Команда 'scr' (или 'screen') запускает передачу; байты идут порциями из
// screenshot_loop(), который вызывается в той же UI-задаче, что и ui_loop().
bool screenshot_handle_line(const char* line);  // true — команда наша
void screenshot_loop();                         // передача очередной порции
bool screenshot_busy();                         // идёт выгрузка

#endif
