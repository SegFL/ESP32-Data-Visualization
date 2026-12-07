#ifndef SERIALCOM_H
#define SERIALCOM_H

#include <Arduino.h>
#include <HardwareSerial.h>
#include "modulos/led_dirver/led_driver.h"




void serialComInit();
char readSerialChar();
void writeSerialCom(String data);
void writeSerialComln(String data);

int serialComAvailable();

void clearScreen();
void clearScreenAndHistory();

void serialComInit();
char readSerialChar();
void writeSerialComln(String data);
void writeSerialComlnDATA(String data);
void writeSerialComlnCOMMAND(String data);
//Cambia elmodo de funcionameinto del sistmea
//TRUE: Envia los datos de los sensores por la interfaz serie
//FALSE: El sistema funciona normalmente como menu
void changeMode(bool mode);
//Vevuelve TRUE si esta en modo send data
bool sendDataStatus();


// Función original para String
void writeSerialCom(String data);

// Sobrecarga para int
void writeSerialCom(int data);

// Sobrecarga para float
void writeSerialCom(float data);

// Sobrecarga para double
void writeSerialCom(double data);

void writeSerialCom(unsigned long data);

void writeSerialComlnAPP(String data);

void writeSerialComlnDATA(const char* data);

#endif // SERIALCOM_H

