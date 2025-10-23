#include "SDreader.h"

// Create the new data file
// Write all data to the newest file
// Close and save everything once the user exits whatever mode they are using to collect the data

// Constructor
SDreader::SDreader(int cspin)
{

}

int SDreader::begin(){
    pinMode(cspin, OUTPUT);

    // Check for SD card
    if(!SD.begin(cspin)){
        return 0; // Return this error message (cancel arduino set up)
    }    
}

void SDreader::findfile(){
    countfile = SD.open("data/");
      while(true){
        File entry =  countfile.openNextFile();
        if (!entry){
          break;
        }
        entry.close();
        filecount++;
      }

      filecount++; //Add one to fileCount to create the next file

      String filename =  String("data/data_") + filecount + String(".csv");
      myFile = SD.open(filename, FILE_WRITE); // Create file and write to file
}

int SDreader::writedata(String data){
    findfile(); // Ensure your functions make header for your data within those functions to allow for modularity

    // Write to the file, assuming you can open it
    if(myFile){
        myFile.println(data); // Take the string of characters and write to file and then add a carriage return
    }
    else{
        return 0; // Returen this error message
    }
    myFile.close(); // Close file at end of function call
}

// Getters

// Setters
