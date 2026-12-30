Example for Firmware Update on Nuvoton's TrustZone capable platform
###################################################################

Overview
========

This example demonstrates secure firmware update on a Nuvoton platform that supports
`TrustedFirmware-M`_ and Arm TrustZone.  It combines three separate programs,
which follow the security partition defined by the platform.  The example
walks through updating both the secure `TF-M`_ image and the non-secure
application image: new images are uploaded to their secondary slots, requested
for trial installation, and then either accepted or rolled back if left
unconfirmed after reboot:

- `MCUboot`_ runs in the Secure Processing Environment (SPE) and validates and
  boots the signed secure and non-secure images.
- `TF-M`_ also runs in the SPE and provides secure services, including the PSA
  Firmware Update API used to manage firmware update images.
- `SMP server`_ runs in the Non-Secure Processing Environment (NSPE) and exposes
  device management over a USB connection.

  When `TF-M`_ is enabled, `SMP server`_ routes firmware-management requests to
  the secure firmware update service through the `PSA Firmware Update API`_,
  rather than using the `MCUboot`_ image management API directly.  The host can
  use the SMP interface to upload images, request a trial installation, check
  image status, and accept or reject the trial update.  `TF-M`_ handles these
  operations within the SPE through the PSA-defined interface, while
  `MCUboot`_ remains responsible for validating and booting images.  This
  separation lets the NSPE provide a convenient management interface without
  directly controlling the secure boot process or accessing secure update
  operations outside the defined API.

.. _TrustedFirmware-M: https://www.trustedfirmware.org/projects/tf-m/
.. _TF-M: `TrustedFirmware-M`_
.. _Platform Security Architecture: https://www.arm.com/architecture/security-features/platform-security
.. _PSA: `Platform Security Architecture`_
.. _PSA Firmware Update API: https://arm-software.github.io/psa-api/fwu/
.. _PSA FWU API: `PSA Firmware Update API`_
.. _MCUboot: https://docs.mcuboot.com/
.. _SMP server: https://docs.zephyrproject.org/latest/samples/subsys/mgmt/mcumgr/smp_svr/README.html
.. _smp_svr: `SMP server`_

Support board targets
---------------------

+----------------------+-------------------------------+-----------------------+
| Board                | Zephyr target                 |Comment                |
+======================+===============================+=======================+
| `NuMaker-M3351KI`_   | numaker_m3351ki/m335xxx/ns    |Non-secure board target|
+----------------------+-------------------------------+-----------------------+

.. _NuMaker-M3351KI: https://docs.zephyrproject.org/latest/boards/nuvoton/numaker_m3351ki/doc/index.html
.. _NuMaker-M3351KI board: `NuMaker-M3351KI`_

Hardware requirements
---------------------

- `NuMaker-M3351KI board`_

.. hint:: This example requires a platform that supports `TF-M`_.
   The `NuMaker-M3351KI board`_ is used in this document to demonstrate the
   firmware update procedure.

- USB Type-C cable

Software requirements
---------------------

- Host operating system: Windows 10 64-bit or afterwards

  Most users of Nuvoton's Cortex-M series SoC develop on Windows,
  so this document favors this environment.

  The command examples are verified in Git Bash on Windows.  If you use another
  shell, adjust shell-specific syntax such as line continuations, quotation
  marks, and escape characters as needed.  In Bash, use a backslash (``\``)
  for line continuation.

- `Zephyr development environment`_

  .. _Zephyr development environment: https://docs.zephyrproject.org/latest/develop/index.html

- `Git`_

  This document favors Git Bash as CLI environment.

  .. _Git: https://git-scm.com/

- Cross GCC compiler

  Use `Zephyr SDK toolchain`_ instead of `Arm GNU Toolchain`_ to avoid build failure
  caused by toolchain discrepancy.

  .. _Zephyr SDK toolchain: https://docs.zephyrproject.org/latest/develop/getting_started/index.html#install-the-zephyr-sdk
  .. _Arm GNU Toolchain: https://developer.arm.com/Tools%20and%20Software/GNU%20Toolchain

- PyOCD

  Zephyr uses pyOCD to flash the built binaries.  Because pyOCD does not
  include built-in support for the M3351 series, add support by installing a
  Nuvoton CMSIS-Pack:

  - Download ``Nuvoton.NuMicroM33_DFP.x.y.z.pack`` from `Nuvoton’s CMSIS Packs
    <https://github.com/OpenNuvoton/cmsis-packs>`_, replacing ``x.y.z`` with
    the latest available version.
  - In the west workspace directory (``zephyrproject``), create a file named
    ``pyocd.yaml`` and specify the downloaded pack in it:

  .. code-block:: yaml

    pack:
      - C:\Users\<USER>\Downloads\Nuvoton.NuMicroM33_DFP.<x.y.z>.pack

  Run ``west topdir`` to verify the location of the west workspace.

- `mcumgr-client`_

  This command-line tool is used to interact with ``smp_svr`` program
  for device management.

  .. _mcumgr-client: https://github.com/vouch-opensource/mcumgr-client/

Building and Running
====================

Updating the source code
------------------------

The changes needed for this example have not yet been upstreamed to the
mainline repositories.  Before building, switch the Zephyr, Trusted Firmware-M,
and Nuvoton HAL repositories to the branches specified below.  Update the west
modules after checking out the Zephyr branch, then switch the affected modules
to their respective branches as shown.  Using other revisions may result in
build failures or behavior that differs from this procedure.

For ``zephyr`` repository, switch to the ``nvt_m3351_enable_tfm`` branch:

.. code-block:: console

    $ cd `west topdir`
    $ cd zephyr
    $ git remote add opennuvoton https://github.com/OpenNuvoton/zephyr
    $ git fetch opennuvoton
    $ git checkout -b nvt_m3351_enable_tfm opennuvoton/nvt_m3351_enable_tfm

Update west modules:

.. code-block:: console

    $ cd `west topdir`
    $ west update

For ``trusted-firmware-m`` repository, switch to the ``nuvoton_zephyr_m3351`` branch:

.. code-block:: console

    $ cd `west topdir`
    $ cd modules/tee/tf-m/trusted-firmware-m
    $ git remote add opennuvoton https://github.com/OpenNuvoton/trusted-firmware-m
    $ git fetch opennuvoton
    $ git checkout -b nuvoton_zephyr_m3351 opennuvoton/nuvoton_zephyr_m3351

For ``hal_nuvoton`` repository, switch to the ``master`` branch:

.. code-block:: console

    $ cd `west topdir`
    $ cd modules/hal/nuvoton
    $ git fetch upstream
    $ git checkout -b master upstream/master

Building the example
--------------------

Build the `SMP server`_ twice to produce an initial firmware set and an update.
Each build also builds `MCUboot`_ for secure boot and `TF-M`_ for secure
services.  The secure `TF-M`_ image and the non-secure `SMP server`_ image
have separately configured version numbers:

- The first build produces `TF-M`_ version ``v1.0.0`` and `SMP server`_
  version ``v2.0.0``.  Flash this firmware set to the board initially.
- The second build produces `TF-M`_ version ``v1.0.1`` and `SMP server`_
  version ``v2.0.1``.  Upload its signed images later as the update candidates.

The commands use separate build directories so both sets remain available.
The different version numbers also make it possible to verify which images are
running after the update and subsequent resets.

Change to the west workspace directory:

.. code-block:: console

    $ cd `west topdir`

First, build the initial firmware for the non-secure board target.  The command
sets the secure `TF-M`_ image version to ``v1.0.0`` and the non-secure
`SMP server`_ image version to ``v2.0.0``.  The output is stored in
``build_tfm_v1_0_0``, which is used to flash the board in the next section:

.. code-block:: console

    $ west -v build \
    -b numaker_m3351ki/m335xxx/ns \
    -d build_tfm_v1_0_0 \
    --extra-conf cdc.conf \
    --extra-conf shell-mgmt.conf \
    --extra-dtc-overlay usb.overlay \
    zephyr/samples/subsys/mgmt/mcumgr/smp_svr \
    -- \
    -DCONFIG_USBD_CDC_ACM_LOG_LEVEL_WRN=y \
    -DCONFIG_BOOTLOADER_MCUBOOT=n \
    -DCONFIG_TFM_IMAGE_VERSION_S='"1.0.0"' \
    -DCONFIG_TFM_IMAGE_VERSION_NS='"2.0.0"' \
    -DCONFIG_MCUMGR_GRP_OS_MCUMGR_PARAMS=y \
    -DCONFIG_IMG_ENABLE_IMAGE_CHECK=y

Next, build the update candidates for the same board target, setting the secure
`TF-M`_ image version to ``v1.0.1`` and the non-secure `SMP server`_ image
version to ``v2.0.1``.  This build stores its output in ``build_tfm_v1_0_1``,
leaving the initial build intact.  The signed images from this directory are
uploaded to the board in the next section:

.. code-block:: console

    $ west -v build \
    -b numaker_m3351ki/m335xxx/ns \
    -d build_tfm_v1_0_1 \
    --extra-conf cdc.conf \
    --extra-conf shell-mgmt.conf \
    --extra-dtc-overlay usb.overlay \
    zephyr/samples/subsys/mgmt/mcumgr/smp_svr \
    -- \
    -DCONFIG_USBD_CDC_ACM_LOG_LEVEL_WRN=y \
    -DCONFIG_BOOTLOADER_MCUBOOT=n \
    -DCONFIG_TFM_IMAGE_VERSION_S='"1.0.1"' \
    -DCONFIG_TFM_IMAGE_VERSION_NS='"2.0.1"' \
    -DCONFIG_MCUMGR_GRP_OS_MCUMGR_PARAMS=y \
    -DCONFIG_IMG_ENABLE_IMAGE_CHECK=y

Running the example
-------------------

To run the example, flash the initial firmware to the board, observe the boot
messages, and then use the host to upload and confirm the update images.

- Configure a host serial terminal for **115200 baud, 8 data bits, no parity,
  and 1 stop bit (115200/8-N-1)** to monitor the boot messages.
- Use `mcumgr-client`_ over USB to communicate with the `SMP server`_ and
  perform the firmware update operations described below.

First, flash the initial build containing `MCUboot`_, `TF-M`_ version
``v1.0.0``, and `SMP server`_ version ``v2.0.0``:

.. code-block:: console

  $ west flash \
  -d build_tfm_v1_0_0

On host terminal, we would see `MCUboot`_ boot messages:

.. code-block:: console

    [INF] Starting bootloader
    [WRN] This device was provisioned with dummy keys. This device is NOT SECURE
    [INF] PSA Crypto init done, sig_type: EC-P256
    [INF] Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
    [INF] Scratch: magic=unset, swap_type=0x1, copy_done=0x3, image_ok=0x3
    [INF] Boot source: primary slot
    [INF] Image index: 1, Swap type: none
    [INF] Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
    [INF] Scratch: magic=unset, swap_type=0x1, copy_done=0x3, image_ok=0x3
    [INF] Boot source: primary slot
    [INF] Image index: 0, Swap type: none
    [INF] Bootloader chainload address offset: 0x20000
    [INF] Image version: v1.0.0
    [INF] Jumping to the first image slot

The image `TF-M`_ of version ``v1.0.0`` is chain-loaded and initialized:

.. code-block:: console

    [INF] [Crypto] Provision entropy seed...
    [INF] [Crypto] Provision entropy seed... complete.
    [INF] [PS] Encryption alg: 0x5500100

The image `SMP server`_ of version ``v2.0.0`` is chain-loaded and initialized:

.. code-block:: console

    *** Booting Zephyr OS build v4.5.0

Plug-in USB cable:

.. code-block:: console

    <inf> usbd_core: Actual device speed 1
    <inf> usbd_core: Actual device speed 1

In Windows **Device Manager**, expand **Ports (COM & LPT)** and identify the
COM port that appears when the board's USB connection is plugged in.  Note its
port name, for example ``COM5``, and substitute it for ``<COM-SMP>`` in the
following `mcumgr-client`_ commands.  This is the port used to communicate
with the `SMP server`_; it may differ from the port used to monitor boot
messages.

Upload the image `TF-M`_ of version ``v1.0.1`` to image 0 secondary slot and `SMP server`_ of version ``v2.0.1`` to image 1 secondary slot:

.. code-block:: console

    $ mcumgr-client \
    --device <COM-SMP> \
    --mtu 128 \
    upload --slot 0 \
    build_tfm_v1_0_1/zephyr/tfm_s_signed.bin

.. code-block:: console

    $ mcumgr-client \
    --device <COM-SMP> \
    --mtu 128 \
    upload --slot 1 \
    build_tfm_v1_0_1/zephyr/zephyr_ns_signed.bin

.. caution:: Though it is confusing, ``--slot 0`` is to target image 0 secondary slot and ``--slot 1`` is to target image 1 secondary slot.

List the images installed:

.. code-block:: console

    $ mcumgr-client --device <COM-SMP> list

.. code-block:: console

    response: {
    "images": [
      {
        "image": 0,
        "slot": 0,
        "version": "1.0.0",
        "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
        "bootable": true,
        "pending": false,
        "confirmed": true,
        "active": true,
        "permanent": false
      },
      {
        "image": 0,
        "slot": 1,
        "version": "255.255.65535.4294967295",
        "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
        "bootable": true,
        "pending": false,
        "confirmed": false,
        "active": false,
        "permanent": false
      },
      {
        "image": 1,
        "slot": 0,
        "version": "2.0.0",
        "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
        "bootable": true,
        "pending": false,
        "confirmed": true,
        "active": true,
        "permanent": false
      },
      {
        "image": 1,
        "slot": 1,
        "version": "255.255.65535.4294967295",
        "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
        "bootable": true,
        "pending": false,
        "confirmed": false,
        "active": false,
        "permanent": false
      }
    ],
    "splitStatus": "NotApplicable"
  }

.. note:: Not all fields are valid because `PSA FWU API`_ doesn't support them.

          - The field ``version`` is valid for only primary slot.
          - The field ``hash`` is invalid for both primary and secondary slots.
          - The field ``permanent`` is invalid for both primary and secondary slots.

Install the uploaded images `TF-M`_ of version ``v1.0.1`` and `SMP server`_ of version ``v2.0.1`` for trial.

.. code-block:: console

    $ mcumgr-client \
    --device <COM-SMP> \
    test --confirm false \
    <HASH-SMP>

.. caution:: Specify `--confirm false` or just leave it out.
  This corresponds to `PSA FWU API`_ function ``psa_fwu_request_install()``
  which is used to request installation of the uploaded image.
  The installation is not confirmed yet.

.. note:: The ``<HASH-SMP>`` parameter is unused for `PSA FWU API`_ and can be any value, e.g.
   ``ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff``.

Reset the device for firmware update:

.. code-block:: console

    $ mcumgr-client --device <COM-SMP> reset

The versions would change to ``v1.0.1`` and ``v2.0.1`` after the device is reset:

.. code-block:: console

    [INF] Starting bootloader
    [WRN] This device was provisioned with dummy keys. This device is NOT SECURE
    [INF] PSA Crypto init done, sig_type: EC-P256
    [INF] Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
    [INF] Scratch: magic=unset, swap_type=0x1, copy_done=0x3, image_ok=0x3
    [INF] Boot source: primary slot
    [INF] Image index: 1, Swap type: test
    [INF] Starting swap using scratch algorithm.
    [INF] Primary image: magic=good, swap_type=0x1, copy_done=0x3, image_ok=0x1
    [INF] Scratch: magic=bad, swap_type=0x0, copy_done=0x2, image_ok=0x2
    [INF] Boot source: primary slot
    [INF] Image index: 0, Swap type: test
    [INF] Starting swap using scratch algorithm.
    [INF] Bootloader chainload address offset: 0x20000
    [INF] Image version: v1.0.1
    [INF] Jumping to the first image slot

Accept the new versions ``v1.0.1`` and ``v2.0.1``:

.. code-block:: console

    $ mcumgr-client \
    --device <COM-SMP> \
    test --confirm true \
    <HASH-SMP>

.. caution:: Specify `--confirm true` to accept the new versions.
  This corresponds to `PSA FWU API`_ function ``psa_fwu_accept()``
  which is used to accept the new versions.
  Now the new versions are confirmed.

.. note:: If `test --confirm true` is not issued, the new versions
  will be reverted to the previous versions after the device is reset.
  The effect is the same as `PSA FWU API`_ function ``psa_fwu_reject()``
  which is used to reject the new versions.

Re-reset the device:

.. code-block:: console

    $ mcumgr-client --device <COM-SMP> reset

Due to above acceptance, the versions would remain ``v1.0.1`` and ``v2.0.1`` after the device is reset:

.. code-block:: console

    [INF] Starting bootloader
    [WRN] This device was provisioned with dummy keys. This device is NOT SECURE
    [INF] PSA Crypto init done, sig_type: EC-P256
    [INF] Primary image: magic=good, swap_type=0x2, copy_done=0x1, image_ok=0x1
    [INF] Scratch: magic=bad, swap_type=0x1, copy_done=0x2, image_ok=0x2
    [INF] Boot source: none
    [INF] Image index: 1, Swap type: none
    [INF] Primary image: magic=good, swap_type=0x2, copy_done=0x1, image_ok=0x1
    [INF] Scratch: magic=bad, swap_type=0x1, copy_done=0x2, image_ok=0x2
    [INF] Boot source: none
    [INF] Image index: 0, Swap type: none
    [INF] Bootloader chainload address offset: 0x20000
    [INF] Image version: v1.0.1
    [INF] Jumping to the first image slot

Re-list the images installed. Note the versions remain ``v1.0.1`` and ``v2.0.1``:

.. code-block:: console

    $ mcumgr-client --device <COM-SMP> list

.. code-block:: console

    response: {
      "images": [
        {
          "image": 0,
          "slot": 0,
          "version": "1.0.1",
          "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
          "bootable": true,
          "pending": false,
          "confirmed": true,
          "active": true,
          "permanent": false
      },
      {
        "image": 1,
          "slot": 0,
          "version": "2.0.1",
          "hash": "ffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff",
          "bootable": true,
          "pending": false,
          "confirmed": true,
          "active": true,
          "permanent": false
        }
      ],
      "splitStatus": "NotApplicable"
    }
