from PyQt5 import QtWidgets
import queue

import LivePlotter as LP
import SerialReaderandCSVWriter as RWr

if __name__ == "__main__":
    data_queue = queue.Queue()

    stop_flag, threads = RWr.start_ReadandWrite(data_queue)

    app = QtWidgets.QApplication([])
    window = LP.MainWindow(data_queue)
    window.show()
    app.exec()

    stop_flag.set()
    for t in threads:
        t.join()