from PyQt5 import QtWidgets
import queue

import LivePlotter as LP
import SerialReaderandCSVWriter as RWr

if __name__ == "__main__":
    # Just uncomment the one you want to be the Y label
    Y_label = "Grip Force (N)"
    # Y_label = "Motor Force (N)"
    # Y_label = "Current Draw (mA)"

    logger_queue = queue.Queue()
    plotter_queue = queue.Queue()

    stop_flag, threads = RWr.start_ReadandWrite(logger_queue, plotter_queue)

    app = QtWidgets.QApplication([])
    window = LP.MainWindow(plotter_queue, Y_label)
    window.show()
    app.exec()

    stop_flag.set()
    for t in threads:
        t.join()