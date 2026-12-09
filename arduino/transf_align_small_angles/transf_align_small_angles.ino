
// https://osquant.com/papers/recursive-least-squares-linear-regression/
#include "Arduino_NineAxesMotion.h"        //Contains the bridge code between the API and the Arduino Environment
#include "Modulino.h"
#include <ArduinoEigen.h> // eigen
#include <Wire.h>         // ?

using Eigen::MatrixXf;
//MatrixXf Xi=MatrixXf::Zero(3,6);
MatrixXf hi=MatrixXf::Zero(6,3);
MatrixXf wi=MatrixXf::Zero(3,1);
MatrixXf yi=MatrixXf::Zero(6,1);
MatrixXf Pi=MatrixXf::Identity(3,3);
MatrixXf Gi=MatrixXf::Zero(3,6);
MatrixXf I=MatrixXf::Identity(6,6);
MatrixXf temp=MatrixXf::Identity(6,6);

NineAxesMotion mySensor;         //Object that for the sensor 
unsigned long lastStreamTime = 0;     //To store the last streamed time stamp
const int streamPeriod = 50;          //To stream at 20Hz without using additional timers (time period(ms) =1000/frequency(Hz))

ModulinoMovement movement; // Create a ModulinoMovement
ModulinoKnob encoder; // Create a ModulinoKnob
ModulinoPixels leds;

int brightness = 50;
int l;
float lambda=1.0;

void print_mtxf(const Eigen::MatrixXf& X);

void setup() //This code is executed once
{
  //Peripheral Initialization
  Serial.begin(9600);           //Initialize the Serial Port to view information on the Serial Monitor
  Wire.begin();                    //Initialize I2C communication to the let the library communicate with the sensor.
  Wire.setClock(I2C_MASTER_RATE_FAST);
  //Sensor Initialization
  mySensor.initSensor();          //The I2C Address can be changed here inside this function in the library
  mySensor.setOperationMode(OPERATION_MODE_NDOF);   //Can be configured to other operation modes as desired
  mySensor.setUpdateMode(MANUAL);	//The default is AUTO. Changing to MANUAL requires calling the relevant update functions prior to calling the read functions
  //Setting to MANUAL requires fewer reads to the sensor
  Modulino.begin();
  // Detect and connect to movement sensor module
  movement.begin();
  encoder.begin();
  leds.begin();
}

void loop() //This code is looped forever
{
  if ((millis() - lastStreamTime) >= streamPeriod)
  {
    lastStreamTime = millis();
    mySensor.updateAccel();       
    mySensor.updateGyro();        //Update the Gyro data into the structure of the object
    movement.update();          //Update the Modulino data into the structure of the object
    //mySensor.updateCalibStatus();  //Update the Calibration Status

    hi(1,0)=mySensor.readAccelZ();
    hi(0,2)=mySensor.readAccelY();
    hi(2,1)=mySensor.readAccelX();
    hi(0,1)=-hi(1,0);
    hi(2,0)=-hi(0,2);
    hi(1,2)=-hi(2,1);

    hi(4,0)=mySensor.readGyroZ();
    hi(3,2)=mySensor.readGyroY();
    hi(5,1)=mySensor.readGyroX();
    hi(3,1)=-hi(4,0);
    hi(5,0)=-hi(3,2);
    hi(4,2)=-hi(5,1);

    yi(0,0)=hi(2,1)-movement.getX()*9.81; //
    yi(1,0)=hi(0,2)-movement.getY()*9.81; //
    yi(2,0)=hi(1,0)-movement.getZ()*9.81; //
    yi(3,0)=hi(5,1)-movement.getRoll(); //
    yi(4,0)=hi(3,2)-movement.getPitch(); //
    yi(5,0)=hi(4,0)-movement.getYaw(); //

    temp=I*lambda+(hi*Pi*hi.transpose());
    Gi=Pi*hi.transpose()*temp.inverse();
    wi=wi+Gi*(yi-(hi*wi));
    Pi=(Pi-Gi*hi*Pi)/lambda;

    Serial.print(wi(0,0)*57.295); //Heading data
    Serial.print(" ");
    Serial.print(wi(1,0)*57.295);
    Serial.print(" ");
    Serial.println(wi(2,0)*57.295);
    
    l=encoder.get();
    if (l>8){encoder.set(8); l=8;}
    if (l<0){encoder.set(0); l=0;}
    lambda=1.0-l/100.0;

    for (int i = 0; i < l; i++) {
    // Set each LED (index, color, brightness)
    // Available colors: RED, BLUE, GREEN, VIOLET, WHITE
      leds.set(i, BLUE, brightness);
     // Update the physical LEDs with new settings
      leds.show();
    }
    for (int i = l; i < 8; i++) {
    // Set each LED (index, color, brightness)
    // Available colors: RED, BLUE, GREEN, VIOLET, WHITE
      leds.set(i, BLUE, 0);
     // Update the physical LEDs with new settings
      leds.show();
    }    
  }    

}

void print_mtxf(const Eigen::MatrixXf& X)  
{
    int i, j, nrow, ncol;
    
    nrow = X.rows();
    ncol = X.cols();

    Serial.print("nrow: "); Serial.println(nrow);
    Serial.print("ncol: "); Serial.println(ncol);       
    Serial.println();
    
    for (i=0; i<nrow; i++)
    {   
        for (j=0; j<ncol; j++)
        {
            Serial.print(X(i,j), 6);   // print 6 decimal places
            Serial.print(", ");
        }
        Serial.println();
    }
    Serial.println();
}

