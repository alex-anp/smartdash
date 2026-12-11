#ifndef SERIAL_CLI_H
#define SERIAL_CLI_H

// USB Serial: разбор команд и печать их результата.
// Отдельный модуль, потому что консоль знает про sim/nav/ui/trip/fuel, а
// хранилище — нет: ему нужны только файлы и NVS.
void serial_cli_loop();

#endif
