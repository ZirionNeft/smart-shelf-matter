# Сборка и прошивка

## Окружение

- Классическая ESP32, например ESP32-DevKitC с ESP32-WROOM-32, флеш-память 4 МБ. Цель ESP-IDF — `esp32`.
- Linux или Windows с Ubuntu в WSL 2. Для прошивки из WSL передайте USB–UART адаптер в Linux через [usbipd-win](https://learn.microsoft.com/windows/wsl/connect-usb).
- Проверенные версии — **ESP-IDF v5.5.4** и **ESP-Matter release/v1.6**, ревизия `cd84eca0536c8e2cd777fe038f88666e6e62bb67`.

Установите системные зависимости на Ubuntu или Debian и подготовьте SDK.

```bash
sudo apt update
sudo apt install -y git wget flex bison gperf python3 python3-pip python3-venv \
  cmake ninja-build ccache libffi-dev libssl-dev dfu-util libusb-1.0-0 \
  build-essential pkg-config

mkdir -p ~/esp
cd ~/esp
git clone --branch v5.5.4 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf
./install.sh esp32
source ./export.sh

cd ~/esp
git clone --branch release/v1.6 https://github.com/espressif/esp-matter.git
cd esp-matter
git checkout cd84eca0536c8e2cd777fe038f88666e6e62bb67
git submodule update --init --depth 1
cd connectedhomeip/connectedhomeip
./scripts/checkout_submodules.py --platform esp32 linux --shallow
cd ../..
./install.sh --no-host-tool
source ./export.sh
```

В новом терминале снова активируйте SDK, перейдите в корень скачанного или клонированного репозитория и соберите проект.

```bash
source ~/esp/esp-idf/export.sh
source ~/esp/esp-matter/export.sh
idf.py set-target esp32
idf.py build
```

Образ приложения появится в `build/smart_shelf_matter.bin`. Для первой записи нужны также загрузчик и таблица разделов. `idf.py flash` определяет их адреса из настроек проекта.

Справка по установке и окружению доступна в документации [ESP-IDF 5.5.4](https://docs.espressif.com/projects/esp-idf/en/v5.5.4/esp32/get-started/index.html) и [ESP-Matter release/v1.6](https://github.com/espressif/esp-matter/blob/cd84eca0536c8e2cd777fe038f88666e6e62bb67/docs/en/developing.rst).

## Запись по USB

На время прошивки оставьте мощные нагрузки выключенными и запитайте ESP32 через USB. Закройте другие программы, которые держат последовательный порт. На Linux проверьте наличие `/dev/ttyUSB*` или `/dev/ttyACM*`. В командах ниже замените `/dev/ttyUSB0` своим портом.

**Первичная прошивка**

```bash
idf.py -p /dev/ttyUSB0 flash monitor
```

**Обновление с той же таблицей разделов, если текущее приложение загружается из `ota_0`**

```bash
idf.py -p /dev/ttyUSB0 app-flash monitor
```

`app-flash` записывает только приложение по адресу `0x20000`. Если журнал загрузки показывает `ota_1`, сначала проверьте, какой раздел будет выбран после обновления. Сопряжение Matter и настройки Wi‑Fi находятся в NVS. Стирание флеш-памяти командой `erase-flash` удаляет эти данные.

Если автоматический вход в загрузчик не сработал, удерживайте BOOT, кратко нажмите EN/RESET, отпустите BOOT после входа в загрузчик и повторите запись. Скорость монитора по умолчанию — **115200 бод**, выход — **Ctrl+]**. [Справка IDF Monitor](https://docs.espressif.com/projects/esp-idf/en/release-v5.5/esp32/api-guides/tools/idf-monitor.html)

## Первый запуск

1. Убедитесь, что в UART есть восемь строк `Shelf … PWM initialized`.
2. Подключите модуль AHT20 + BMP280 по схеме. Успешный запуск BMP280 даёт `chip_id=0x58`, затем `BMP280 raw=…` с температурой. BMP280 может находиться на `0x76` или `0x77`, AHT20 отвечает на `0x38`. Три строки с меткой `control_box` показывают номера датчиков Matter и место измерения.
3. Для добавления в домашний контроллер используйте код настройки устройства. Для разработки параметры задаёт ESP-Matter. Для постоянной эксплуатации задайте уникальные данные настройки и ограничьте физический доступ к UART с командной оболочкой. QR-код и строку `MT:…` храните как данные сопряжения.
4. Проверьте включение, изменение яркости и выключение каждой полки. При безопасной проверке охлаждения ориентируйтесь на температуру и `fan duty` в UART. Процент в журнале показывает скважность ШИМ.
5. В контроллере Matter проверьте температуру и влажность. Для проверки давления используйте контроллер с поддержкой Pressure Measurement. Метку «Внутри блока управления» можно прочитать из `Descriptor.TagList` каждого датчика. Если после обновления контроллер видит прежний список endpoint, сначала дождитесь повторного обнаружения устройства.

Распиновка и подключение питания приведены в [электрической схеме](WIRING.md).
