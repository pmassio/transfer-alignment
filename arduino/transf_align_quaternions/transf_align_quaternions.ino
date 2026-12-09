#include "Arduino_NineAxesMotion.h"        //Contains the bridge code between the API and the Arduino Environment
#include "Modulino.h"
#include <ArduinoEigen.h> // eigen
#include <Wire.h>         // ?

using Eigen::MatrixXf;
//MatrixXf Xi=MatrixXf::Zero(3,6);
MatrixXf hi=MatrixXf::Zero(8,4);
MatrixXf qi=MatrixXf::Zero(4,1);
//MatrixXf yi=MatrixXf::Zero(8,1);
MatrixXf Pi=MatrixXf::Identity(4,4);
MatrixXf Gi=MatrixXf::Zero(4,8);
MatrixXf I=MatrixXf::Identity(8,8);
MatrixXf temp=MatrixXf::Identity(8,8);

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
  qi(0,0)=1;
}

void loop() //This code is looped forever
{
  if ((millis() - lastStreamTime) >= streamPeriod)
  {
    lastStreamTime = millis();
    mySensor.updateAccel();
    mySensor.updateGyro();
    movement.update();

    float ax = mySensor.readAccelX();
    float ay = mySensor.readAccelY();
    float az = mySensor.readAccelZ();
    float wx = mySensor.readGyroX();
    float wy = mySensor.readGyroY();
    float wz = mySensor.readGyroZ();

    float ai = movement.getX();
    float aj = movement.getY();
    float ak = movement.getZ();
    float wi = movement.getRoll();
    float wj = movement.getPitch();
    float wk = movement.getYaw();

// ------------------------------------------------------------
// Quaternion homogeneous regressors
//
// Convention:
//
//     u = q* v q
//
// where v is the vector in the master frame xyz,
// and u is the same vector in the slave frame ijk.
//
// The equation is:
//
//     v q - q u = 0
//
// which gives:
//
//     h(v,u) q = 0
//
// with q = [q0 q1 q2 q3]^T.
// ------------------------------------------------------------

// Clear regressor
    hi.setZero();


// ------------------------------------------------------------
// Acceleration matching: rows 0 to 3
// v = [ax ay az]^T, u = [ai aj ak]^T
// ------------------------------------------------------------

    hi(0,0) = 0.0;
    hi(0,1) = ai - ax;
    hi(0,2) = aj - ay;
    hi(0,3) = ak - az;

    hi(1,0) = ax - ai;
    hi(1,1) = 0.0;
    hi(1,2) = -(az + ak);
    hi(1,3) = ay + aj;

    hi(2,0) = ay - aj;
    hi(2,1) = az + ak;
    hi(2,2) = 0.0;
    hi(2,3) = -(ax + ai);

    hi(3,0) = az - ak;
    hi(3,1) = -(ay + aj);
    hi(3,2) = ax + ai;
    hi(3,3) = 0.0;


// ------------------------------------------------------------
// Angular-rate matching: rows 4 to 7
// v = [wx wy wz]^T, u = [wi wj wk]^T
// ------------------------------------------------------------

    hi(4,0) = 0.0;
    hi(4,1) = wi - wx;
    hi(4,2) = wj - wy;
    hi(4,3) = wk - wz;

    hi(5,0) = wx - wi;
    hi(5,1) = 0.0;
    hi(5,2) = -(wz + wk);
    hi(5,3) = wy + wj;

    hi(6,0) = wy - wj;
    hi(6,1) = wz + wk;
    hi(6,2) = 0.0;
    hi(6,3) = -(wx + wi);

    hi(7,0) = wz - wk;
    hi(7,1) = -(wy + wj);
    hi(7,2) = wx + wi;
    hi(7,3) = 0.0;


// ------------------------------------------------------------
// Recursive least squares with artificial measurement y = 0
//
// Standard RLS:
//
//     q = q + G (0 - h q)
//
// hence:
//
//     q = q - G h q
// ------------------------------------------------------------

    temp = I * lambda + (hi * Pi * hi.transpose());
    Gi = Pi * hi.transpose() * temp.inverse();

    qi = qi - Gi * hi * qi;

    Pi = (Pi - Gi * hi * Pi) / lambda;


// ------------------------------------------------------------
// Enforce quaternion unit norm
// ------------------------------------------------------------

    float qnorm = sqrt(qi(0,0) * qi(0,0) + qi(1,0) * qi(1,0) + qi(2,0) * qi(2,0) + qi(3,0) * qi(3,0));

    if (qnorm > 1.0e-6) {
        qi = qi / qnorm;
    }

// Optional: fix the sign ambiguity, because q and -q represent
// the same rotation. This avoids jumps in the displayed Euler angles.
    if (qi(0,0) < 0.0) {
        qi = -qi;
    }


// ------------------------------------------------------------
// Convert quaternion to rotation matrix
//
// Convention used here:
//
//     u = q* v q
//
// so the matrix below maps xyz components to ijk components.
// ------------------------------------------------------------

    float q0 = qi(0,0);
    float q1 = qi(1,0);
    float q2 = qi(2,0);
    float q3 = qi(3,0);

    float R00 = 1.0 - 2.0 * (q2*q2 + q3*q3);
    float R01 = 2.0 * (q1*q2 + q0*q3);
    float R02 = 2.0 * (q1*q3 - q0*q2);

    float R10 = 2.0 * (q1*q2 - q0*q3);
    float R11 = 1.0 - 2.0 * (q1*q1 + q3*q3);
    float R12 = 2.0 * (q2*q3 + q0*q1);

    float R20 = 2.0 * (q1*q3 + q0*q2);
    float R21 = 2.0 * (q2*q3 - q0*q1);
    float R22 = 1.0 - 2.0 * (q1*q1 + q2*q2);


// ------------------------------------------------------------
// Extract X-Y-Z Euler angles from the same convention as the lab:
//
// R(phi, theta, psi) =
//
// [ cos psi cos theta, ... ]
// [ sin psi cos theta, ... ]
// [ -sin theta,       ... ]
//
// Therefore:
//
// theta = -asin(R20)
// phi   = atan2(R21, R22)
// psi   = atan2(R10, R00)
// ------------------------------------------------------------

    float theta = -asin(R20);
    float phi   = atan2(R21, R22);
    float psi   = atan2(R10, R00);


// ------------------------------------------------------------
// Output Euler angles in degrees
// ------------------------------------------------------------

Serial.print(phi * 57.2957795);
Serial.print(" ");
Serial.print(theta * 57.2957795);
Serial.print(" ");
Serial.println(psi * 57.2957795);
    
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

