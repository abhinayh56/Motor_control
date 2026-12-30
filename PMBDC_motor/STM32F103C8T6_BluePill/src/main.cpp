#include "TB6612FNG.h"
#include "Quadrature_enc.h"

TB6612FNG motorDriver;
Quadrature_enc encoder_1;
Quadrature_enc encoder_2;

double voltInMotorA = 0;
double voltInMotorB = 0;

void setup()
{
  Serial.begin(115200);

  motorDriver.config(PA6, 12, 255);
  motorDriver.configMotorA(PA3, PA5, PA4, false);
  motorDriver.configMotorB(PB1, PA7, PB0, false);

  motorDriver.init();
  motorDriver.initMotorA();
  motorDriver.initMotorB();

  motorDriver.enableMotorA();
  motorDriver.enableMotorB();

  encoder_1.config(5800, PB12, PB13, []() { encoder_1.isrFunction(); });
  encoder_2.config(5800, PB14, PB15, []() { encoder_2.isrFunction(); });

  encoder_1.init();
  encoder_2.init();
}

void loop()
{
  encoder_1.update();
  encoder_2.update();

  Serial.print(encoder_1.getAngle() * RAD_TO_DEG);
  Serial.print("\t");
  Serial.println(encoder_2.getAngle() * RAD_TO_DEG);

  while (Serial.available() > 0)
  {
    voltInMotorA = Serial.readString().toDouble();
    voltInMotorB = voltInMotorA;
  }

  // Serial.print(voltInMotorA);
  // Serial.print("\t");
  // Serial.println(voltInMotorB);

  motorDriver.commandMotorA(voltInMotorA);
  motorDriver.commandMotorB(voltInMotorB);

  delay(10);
}
