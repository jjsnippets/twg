# 1. Installations

## APT Packages

```bash
sudo apt update && sudo apt upgrade -y
```

```bash
sudo apt install -y git
sudo apt install -y build-essential cmake pkg-config
sudo apt install -y gpiod libgpiod-dev
sudo apt install -y v4l-utils ffmpeg
```

```bash
sudo apt install -y samba samba-common-bin
sudo apt install -y i2c-tools
sudo apt install -y tmux htop
```

## MediaMTX (v1.21.4)

at the home directory:

```
mkdir -p ~/mediamtx
cd ~/mediamtx

curl -fL --retry 3 \
  -o mediamtx_v1.21.1_linux_arm64.tar.gz \
  https://github.com/bluenviron/mediamtx/releases/download/v1.21.1/mediamtx_v1.21.1_linux_arm64.tar.gz

tar -tzf mediamtx_v1.21.1_linux_arm64.tar.gz
tar -xzf mediamtx_v1.21.1_linux_arm64.tar.gz

ls -lh mediamtx mediamtx.yml
```

## Repository Bootstrap

```bash
git clone https://github.com/jjsnippets/twg.git
cd twg
git submodule update --init --recursive
```

# 2. Boot Configuration
```bash
sudo nano /boot/firmware/config.txt
```

```ini
dtparam=spi=on
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
dtparam=audio=off
dtoverlay=pwm,pin=12,func=4
```

```bash
sudo reboot
```

# 3. Post-Install Verification

```bash
ls /dev/spidev* /dev/i2c-1 /sys/class/pwm/pwmchip*
i2cdetect -y 1
v4l2-ctl --list-devices
vcgencmd get_throttled
```

