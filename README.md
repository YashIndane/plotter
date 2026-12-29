## Usage -

```
$ python3 -m uvicorn app:app --host 0.0.0.0 --port 8000
```

## Prerequisites
```
1. Add gpio=4=ip,pd at the EOF in /boot/firmware/config.txt

2. Run `iwconfig` — if `Power Management:on`, the Pi's WiFi radio may be sleeping between requests.
Disable with `sudo iw wlan0 set power_save off`.

3. Installing pigpio and running it's daemon: (Not needed, if using Docker)

    $ sudo apt update
    $ sudo apt install -y python3-setuptools python3-full git
    $ sudo wget https://github.com/joan2937/pigpio/archive/refs/tags/v79.tar.gz
    $ sudo tar zxf v79.tar.gz
    $ cd pigpio-79
    $ sudo make
    $ sudo make install
    $ sudo ldconfig
    $ sudo pip3 install pigpio
    $ cd pigpio-79
    $ sudo pigpiod
```
