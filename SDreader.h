#ifndef SDREADER_H
#define SDREADER_H

#include <SPI.h>
#include <SD.h>

class SDreader
{

public:
    SDreader(int cspin); // Constructor
    
    // Functions
    int begin();
    void findfile();
    int writedata(String data);

    // Getters

    // Setters
private:
    const int cspin = 10; // Connect to X on SD Card reader to Digital pin 10 on arduino nano
    File myFile;          // File object to store data
    int filecount= 0;     // Number of files in SD card (incremented later)
    File countfile;
};


#endif //SDREADER_H
