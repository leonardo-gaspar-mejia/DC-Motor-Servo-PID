
import sys

from PySide6.QtWidgets import QApplication

from app.main_window import MainWindow

def main() -> int:
    app = QApplication(sys.argv)
    app.setApplicationName("Control del péndulo")
    app.setOrganizationName("Proyecto de control")

    window = MainWindow()
    window.show()
    return app.exec()

if __name__ == "__main__":
    raise SystemExit(main())
