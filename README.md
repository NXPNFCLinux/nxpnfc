# NXP NFC Kernel Driver

This repository contains the NXP NFC kernel driver for PN7160 and compatible NFC controllers, specifically configured for Raspberry Pi aarch64 systems.

## Features

- **I2C Interface Support**: Optimized for I2C communication with NFC controllers
- **PN7160 Compatible**: Tested with NXP PN7160 NFC controller
- **Raspberry Pi Support**: Built and tested on Raspberry Pi CM4 with aarch64 architecture
- **Device Tree Integration**: Includes device tree overlay for automatic hardware detection
- **Auto-loading**: Configured for automatic module and overlay loading at boot

## Hardware Requirements

- Raspberry Pi with aarch64 architecture (tested on CM4)
- NXP PN7160 NFC controller board
- I2C connection (SDA/SCL)
- GPIO pins for IRQ, VEN, and optionally FW_DWL

## Quick Start

### 1. Build the Kernel Module

```bash
make clean
make
```

### 2. Install the Module and Overlay

```bash
sudo make install
sudo cp pn7160-overlay.dtbo /boot/firmware/overlays/
```

### 3. Configure Boot Loading

Add to `/boot/firmware/config.txt`:
```
dtparam=i2c_arm=on
dtoverlay=pn7160-overlay
```

Add to `/etc/modules`:
```
nxpnfc_i2c
```

### 4. Connect Hardware

Connect your PN7160 according to the pin configuration in the setup guide.

### 5. Reboot and Test

```bash
sudo reboot
# After reboot:
lsmod | grep nxpnfc
ls -la /dev/nxpnfc*
i2cdetect -y 1
```

## Documentation

- **[PN7160_SETUP_GUIDE.md](PN7160_SETUP_GUIDE.md)**: Complete setup and troubleshooting guide
- **[AN13287.pdf](AN13287.pdf)**: NXP application note (if available)

## Repository Structure

```
├── nfc/                    # Kernel module source code
│   ├── common.c           # Common NFC functionality
│   ├── common.h           # Common header definitions
│   ├── i2c_drv.c         # I2C driver implementation
│   ├── i2c_drv.h         # I2C driver header
│   ├── spi_drv.c         # SPI driver (reference)
│   ├── spi_drv.h         # SPI driver header (reference)
│   └── Makefile          # NFC module Makefile
├── pn7160-overlay.dts     # Device tree overlay source
├── Makefile              # Main build configuration
├── Kconfig               # Kernel configuration options
├── PN7160_SETUP_GUIDE.md # Detailed setup documentation
└── README.md             # This file
```

## Supported Hardware

- **Primary**: NXP PN7160 NFC controller
- **Architecture**: ARM aarch64 (Raspberry Pi CM4)
- **Kernel**: 6.12.47+rpt-rpi-v8 (and compatible versions)

## License

GPL v2 - See [LICENSE](LICENSE) file for details.

## Contributing

This is part of the NXPNFCLinux project. Please ensure all changes maintain compatibility with the existing NXP NFC software stack.

## Troubleshooting

See [PN7160_SETUP_GUIDE.md](PN7160_SETUP_GUIDE.md) for detailed troubleshooting steps.

## Character Device

Once loaded successfully, the driver creates `/dev/nxpnfc` which can be used by userspace NFC applications.