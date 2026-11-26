"""Run the bundled esptool using Python isolated mode (-I -S)."""

from pathlib import Path
import sys


def main():
    runtime = Path(__file__).resolve().parent / "runtime"
    sys.path.insert(0, str(runtime))
    try:
        import esptool
        import intelhex
        import serial

        if esptool.__version__ != "4.8.1" or serial.VERSION != "3.5":
            raise ValueError("bundled dependency version mismatch")
        # Eagerly verify the ESP32 stub JSON resource before invoking esptool.
        from esptool.loader import StubFlasher
        StubFlasher("esp32")
        esptool._main()
    except (ImportError, OSError, ValueError) as error:
        print("离线刷写依赖无法加载，请重新解压完整发布包：{}".format(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
