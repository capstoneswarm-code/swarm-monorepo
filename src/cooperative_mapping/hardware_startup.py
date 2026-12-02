"""Retry transient IMU I/O during startup, before any motor command."""
import errno
import sys
import time


def open_imu(factory, config: dict):
    transient = {errno.EREMOTEIO, errno.ETIMEDOUT, errno.EIO}
    for attempt in range(1, 4):
        try:
            return factory(config)
        except OSError as exc:
            if exc.errno not in transient or attempt == 3:
                raise RuntimeError(
                    f"IMU initialization failed on I2C bus {config['i2c_bus']} "
                    f"at address 0x{config['imu_address']:02x}: {exc}"
                ) from exc
            print(f"IMU initialization I/O error (attempt {attempt}/3): {exc}",
                  file=sys.stderr, flush=True)
            time.sleep(0.25)
