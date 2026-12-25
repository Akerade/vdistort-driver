# vdistort-driver

Виртуальный V4L2-драйвер для Linux с пространственными искажениями видеопотока: эффекты «волна» и «тоннель».

## Возможности

- Формат YUYV 640×480, MMAP
- Эффект «волна»: горизонтальный сдвиг строк по синусоиде
- Эффект «тоннель»: радиальное искажение в полярных координатах
- Билинейная интерполяция яркостной компоненты
- Управление через элементы V4L2: `effect_mode`, `amplitude`, `period`, `tunnel_k`

## Сборка
make

text

## Загрузка
sudo modprobe videobuf2_vmalloc
sudo modprobe videobuf2_v4l2
sudo insmod vdistort_driver.ko

text

## Проверка
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 -l
ffplay -f v4l2 -i /dev/video0
v4l2-compliance -d /dev/video0

text

## Управление эффектами
v4l2-ctl -d /dev/video0 -c effect_mode=0 -c amplitude=30 -c period=100
v4l2-ctl -d /dev/video0 -c effect_mode=1 -c tunnel_k=2000

text

## Среда

Разработано и проверено в Astra Linux 1.7 (ядро 5.15.0-33-generic, GCC 8.3.0).
