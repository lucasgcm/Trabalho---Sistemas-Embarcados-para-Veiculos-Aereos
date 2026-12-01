#include <Wire.h>   //Include the Wire.h library so we can communicate with the gyro.

int gyro_address;

unsigned long loop_timer;

bool first_angle;

int temperature;

long acc_x, acc_y, acc_z, acc_total_vector[20], acc_av_vector; // I legitimately don't know why someone declared a vector in here

int acc_axis[3], gyro_axis[3];

double gyro_pitch, gyro_roll, gyro_yaw;

float angle_roll_acc, angle_pitch_acc, angle_pitch, angle_roll, angle_yaw;

float angle_roll_radians, angle_pitch_radians;

float sin_roll, cos_roll, tan_pitch, sec_pitch, tan_sin, tan_cos, sin_sec, cos_sec;

float delta_T = 0.004;  // Given that the loop runs at 250 Hz, I assume the time step must be 4 us

int cal_int;

double gyro_axis_cal[3];

int data;

int loop_counter;


//Setup routine
void setup(){
  Serial.begin(57600);                                                                  //Start the serial port.
  Serial.println("Starting setup lopp");                                                
  Wire.begin();                                                                         //Start the wire library as master
  TWBR = 12;                                                                            //Set the I2C clock speed to 400kHz.
  DDRB |= B00010000;                                                                    //Configure digital poort 12 as output.

  gyro_address = 0x68;                                                                  //Store the gyro address in the variable.

  set_gyro_registers();                                                                 //Set the specific gyro registers.

  while(Serial.available())data = Serial.read();                                        //Empty the serial buffer.
  data = 0;  //Set the data variable back to zero.

  intro();

  if(cal_int != 2000){
      Serial.print("Calibrating the gyro");
      //Let's take multiple gyro data samples so we can determine the average gyro offset (calibration).
      for (cal_int = 0; cal_int < 2000 ; cal_int ++){                                   //Take 2000 readings for calibration.
        if(cal_int % 125 == 0){
          digitalWrite(12, !digitalRead(12));   //Change the led status to indicate calibration.
          Serial.print(".");
        }
        gyro_signalen();                                                                //Read the gyro output.
        gyro_axis_cal[0] += gyro_axis[0];                                               //Ad roll value to gyro_roll_cal.
        gyro_axis_cal[1] += gyro_axis[1];                                               //Ad pitch value to gyro_pitch_cal.
        gyro_axis_cal[2] += gyro_axis[2];                                               //Ad yaw value to gyro_yaw_cal.                                                          //Set digital poort 4, 5, 6 and 7 low.
        delay(3);                                                                       //Wait 3 milliseconds before the next loop.
      }
      Serial.println(".");
      //Now that we have 2000 measures, we need to devide by 2000 to get the average gyro offset.
      gyro_axis_cal[0] /= 2000;                                                         //Divide the roll total by 2000.
      gyro_axis_cal[1] /= 2000;                                                         //Divide the pitch total by 2000.
      gyro_axis_cal[2] /= 2000;                                                         //Divide the yaw total by 2000.
    }

    while(micros() - loop_timer < 4000);                                      //We wait until 4000us are passed.
    loop_timer = micros();                                                    //Set the timer for the next loop.
}

//Main program loop
void loop(){
      
      //Let's get the current gyro data.
      gyro_signalen();

      /// ANGLE CALCULATION ///

      // Divide all gyroscope values by the sensitivity scale factor for FS_SEL=1 and apply noise filter
      gyro_roll  = 0.7*gyro_roll  + 0.3*(gyro_axis[0] / 65.5);
      gyro_pitch = 0.7*gyro_pitch + 0.3*(-gyro_axis[1] / 65.5);
      gyro_yaw   = 0.7*gyro_yaw   + 0.3*(-gyro_axis[2] / 65.5);

      angle_roll_radians  = angle_roll * PI/180;
      angle_pitch_radians = angle_pitch * PI/180;

      sin_roll = sin(angle_roll_radians);
      cos_roll = cos(angle_roll_radians);
      tan_pitch = tan(angle_pitch_radians);
      sec_pitch = 1.0/cos(angle_pitch_radians);

      tan_sin = tan_pitch*sin_roll;
      tan_cos = tan_pitch*cos_roll;
      sin_sec = sin_roll*sec_pitch;
      cos_sec = cos_roll*sec_pitch;

      angle_roll  += (gyro_roll + gyro_pitch*tan_sin + gyro_yaw*tan_cos) * delta_T;
      angle_pitch += (gyro_pitch*cos_roll - gyro_yaw*sin_roll) * delta_T;
      angle_yaw   += (gyro_pitch*sin_sec + gyro_yaw*cos_sec) * delta_T;


      acc_x = acc_axis[0];
      acc_y = acc_axis[1];
      acc_z = acc_axis[2];

      acc_av_vector = sqrt(acc_x*acc_x + acc_y*acc_y + acc_z*acc_z);

      angle_roll_acc  = asin((float) acc_axis[1] / acc_av_vector) * 180/PI;
      angle_pitch_acc = -asin((float) -acc_axis[0] / acc_av_vector) * 180/PI;

      ////////////////////////
      
      if(!first_angle){
        angle_pitch = angle_pitch_acc;                                                 //Set the pitch angle to the accelerometer angle.
        angle_roll = angle_roll_acc;                                                   //Set the roll angle to the accelerometer angle.
        first_angle = true;
      }
      else{
        angle_pitch = angle_pitch * 0.9996 + angle_pitch_acc * 0.0004;                 //Correct the drift of the gyro pitch angle with the accelerometer pitch angle.
        angle_roll = angle_roll * 0.9996 + angle_roll_acc * 0.0004;                    //Correct the drift of the gyro roll angle with the accelerometer roll angle.
      }

      //We can't print all the data at once. This takes to long and the angular readings will be off.
      if(loop_counter == 0)Serial.print("Pitch: ");
      if(loop_counter == 1)Serial.print(angle_pitch ,0);
      if(loop_counter == 2)Serial.print(" Roll: ");
      if(loop_counter == 3)Serial.print(angle_roll ,0);
      if(loop_counter == 4)Serial.print(" Yaw: ");
      if(loop_counter == 5)Serial.println(angle_yaw ,0);

      loop_counter ++;
      if(loop_counter == 60)loop_counter = 0;      

      if(micros() - loop_timer > 4050)digitalWrite(12, HIGH);                   //Turn on the LED if the loop time exceeds 4050us.

    while(micros() - loop_timer < 4000);                                      //We wait until 4000us are passed.
    loop_timer = micros();

}


void set_gyro_registers(){
  //Setup the MPU-6050
  Wire.beginTransmission(gyro_address);                        //Start communication with the address found during search.
  Wire.write(0x6B);                                            //We want to write to the PWR_MGMT_1 register (6B hex)
  Wire.write(0x00);                                            //Set the register bits as 00000000 to activate the gyro
  Wire.endTransmission();                                      //End the transmission with the gyro.

  Wire.beginTransmission(gyro_address);                        //Start communication with the address found during search.
  Wire.write(0x1B);                                            //We want to write to the GYRO_CONFIG register (1B hex)
  Wire.write(0x08);                                            //Set the register bits as 00001000 (500dps full scale)
  Wire.endTransmission();                                      //End the transmission with the gyro

  Wire.beginTransmission(gyro_address);                        //Start communication with the address found during search.
  Wire.write(0x1C);                                            //We want to write to the ACCEL_CONFIG register (1A hex)
  Wire.write(0x10);                                            //Set the register bits as 00010000 (+/- 8g full scale range)
  Wire.endTransmission();                                      //End the transmission with the gyro

  //Let's perform a random register check to see if the values are written correct
  Wire.beginTransmission(gyro_address);                        //Start communication with the address found during search
  Wire.write(0x1B);                                            //Start reading @ register 0x1B
  Wire.endTransmission();                                      //End the transmission
  Wire.requestFrom(gyro_address, 1);                           //Request 1 bytes from the gyro
  while(Wire.available() < 1);                                 //Wait until the 6 bytes are received
  if(Wire.read() != 0x08){                                     //Check if the value is 0x08
    digitalWrite(12,HIGH);                                     //Turn on the warning led
    while(1)delay(10);                                         //Stay in this loop for ever
  }

  Wire.beginTransmission(gyro_address);                        //Start communication with the address found during search
  Wire.write(0x1A);                                            //We want to write to the CONFIG register (1A hex)
  Wire.write(0x03);                                            //Set the register bits as 00000011 (Set Digital Low Pass Filter to ~43Hz)
  Wire.endTransmission();                                      //End the transmission with the gyro
}

void gyro_signalen(){
  Wire.beginTransmission(gyro_address);                        //Start communication with the gyro.
  Wire.write(0x3B);                                            //Start reading @ register 43h and auto increment with every read.
  Wire.endTransmission();                                      //End the transmission.
  Wire.requestFrom(gyro_address,14);                           //Request 14 bytes from the gyro.
  while(Wire.available() < 14);                                //Wait until the 14 bytes are received.
  
  acc_axis[0] = Wire.read()<<8|Wire.read();                    //Add the low and high byte to the acc_x variable.
  acc_axis[1] = Wire.read()<<8|Wire.read();                    //Add the low and high byte to the acc_y variable.
  acc_axis[2] = Wire.read()<<8|Wire.read();                    //Add the low and high byte to the acc_z variable.
  
  temperature = Wire.read()<<8|Wire.read();                    //Add the low and high byte to the temperature variable.
  
  gyro_axis[0] = Wire.read()<<8|Wire.read();                   //Read high and low part of the angular data.
  gyro_axis[1] = Wire.read()<<8|Wire.read();                   //Read high and low part of the angular data.
  gyro_axis[2] = Wire.read()<<8|Wire.read();                   //Read high and low part of the angular data.

  if(cal_int == 2000){
    gyro_axis[0] -= gyro_axis_cal[0];                            //Only compensate after the calibration.
    gyro_axis[1] -= gyro_axis_cal[1];                            //Only compensate after the calibration.
    gyro_axis[2] -= gyro_axis_cal[2];                            //Only compensate after the calibration.
  }
}

//Intro subroutine
void intro(){
  Serial.println(F("Insert your intro here"));
  delay(1500);
}
