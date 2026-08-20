.. _exerciser-app-sample:

Exerciser App Sample
####################

Overview
********

This sample exercises multiple Alif Ensemble peripherals concurrently from
separate threads. With shell enabled (default), threads start after the
``start_exerciser`` command; without shell they start automatically from
``main``.

Peripherals exercised:

* LED blinky (GPIO)
* OSPI flash erase / write / read
* SPI DesignWare LPSPI master internal loopback (with DMA when configured)
* SDHC + FATFS mount / file R/W
* USB CDC-ACM echo (USB device stack next)
* BMI323 accelerometer / gyroscope over I3C
* WM8904 codec analog bypass over I2C (I2S DAI config)

Building and Running
********************

Build for a supported Ensemble board that matches ``app.overlay`` pinmux and
aliases (for example B1/E1C class kits with OSPI flash, LPSPI, SD, USB, I3C
BMI323, and WM8904):

.. code-block:: console

   west build -b <board_target> <app_path>

Flash and open a console. With ``CONFIG_SHELL=y``:

.. code-block:: console

   start_exerciser

Sample Output
=============

.. code-block:: console

   *** Booting Zephyr OS ***
   Exerciser App - Shell Control Mode
   Use 'start_exerciser' command to start all threads
   Shell ready. Type 'help' for available commands.
   uart:~$ start_exerciser
   Starting all exerciser threads...
   Blinky thread started
   OSPI thread started
   SPI thread started
   SD thread started
   USB thread started
   BMI323 thread started
   Codec thread started
   All exerciser threads started successfully!
