from PyQt5 import QtWidgets
import queue

import LivePlotter as LP
import SerialReaderandCSVWriter as RWr

if __name__ == "__main__":
    logger_queue = queue.Queue()
    plotter_queue = queue.Queue()

    stop_flag, threads = RWr.start_ReadandWrite(logger_queue, plotter_queue)

    app = QtWidgets.QApplication([])
    window = LP.MainWindow(plotter_queue)
    window.show()
    app.exec()

    stop_flag.set()
    for t in threads:
        t.join()