
#include <Servo.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#if I2CDEV_COMPLIMINTATION == I2C_ARDUINO_WIRE
#include "Wire.h"
#endif



Servo Serv1;
Servo Serv2; // 1 и 2 работают в одной оси
Servo Serv3;
Servo Serv4; // 3 и 4 в другой

int Serv1Pos = 0;
int Serv2Pos = 0;
int Serv3Pos = 0;
int Serv4Pos = 0;
int a = 0;



float mpuPitch;
float mpuRoll;
float mpuYaw;

MPU6050 mpu; // Показываем что у нас есть датчик (В ней можно указать адрес, но по умолчанию он 0х68)

uint8_t MPUstatus; // состояние прерывания MPU
uint8_t StatDev; // переменная статуса (если 0 = успех, !0 = провал)
uint16_t PackSize;
uint8_t FIFObuf[64];
uint16_t FIFOcount;
// СЮДА ИДУТ ПЕРЕМЕННЫЕ I2C И DMP

Quaternion q;
VectorInt16 aa;       
VectorInt16 aaReal;     
VectorInt16 aaWorld;    
VectorFloat gravity; 
float ypr[3];

#define PITCH 1 // Нужно в этом разобраться!!!!!!!!!!!!!!!!
#define ROLL 2
#define YAW 0

void setup() 
{

  Serv1.attach(10); // Прикрепляем сервы к их местам с ШИМ пинам
  Serv2.attach(9);
  Serv3.attach(5);
  Serv4.attach(6);
  delay(50); // Задержка для пафоса
  Serv1.write(90);
  Serv2.write(-90);
  Serv3.write(90);
  Serv4.write(-90);
  delay(500); // время на любование сервами
  Serv1.write(0);
  Serv2.write(0);
  Serv3.write(0);
  Serv4.write(0);
  delay(500);

  //#if I2CDEV_COMPLIMINTATION == I2C_ARDUINO_WIRE
 //   Wire.begin();
 ///   TWBR = 12; // TWBR - Регистр, для настройки таймера 
 // #elif I2CDEV_COMPLIMINTATION == I2CDEV_BUILTIN_FASTWIRE
 //   Fastwire::setup(200, true);
//#endif
  // В этом куске определяем условие для подключения нужной библиотеки и выставляем частоту

  Serial.begin(115200);
  Serial.println(F("Ищу устройства I2C..."));
  Serial.println(F("=============================="));

  uint8_t FindDev = 0;

  for (uint8_t i = 0; i <= 127; i++)
  {
    Wire.beginTransmission(i); // Обмен данными с устройством, адрес которого i
    uint8_t Kol = Wire.endTransmission();

    if (Kol == 0)
    {
      Serial.print(F("Найдено устройсво с адресом 0x")); // Если нашел устройство I2C
      Serial.print(i, HEX); // HEX - константа, определеяющая формат вывода данных(шестнадцатеричный формат)
      Serial.println(F("."));
      FindDev++;
    }
  }
  if (FindDev == 0)
  {
    Serial.println(F("I2C не найдено."));
    Serial.println(F("=============================="));
  }
  else
  {
    Serial.println(F("Поиск завершен."));
    Serial.print(F("Найдено устройств: "));
    Serial.println(FindDev);
    Serial.println(F("=============================="));
  }
  

  Serial.println(F("Инициализирую I2C устройства")); // F - макрос, который позволяет хранить string в flash памяти(ее просто больше) 
  mpu.initialize(); // команда включения датчика MPU

  Serial.println(F("Проверка соединения..."));
  Serial.println(mpu.testConnection() ? F("Соединение успешно.") : F("Ошибка соединения.")); // Проверяем соединение
  Serial.println(F("Проверка и установка DMP..."));
  StatDev = mpu.dmpInitialize(); // Подключаем DMP

  if (StatDev == 0)
  {
    Serial.println(F("Включаю DMP."));
    mpu.setDMPEnabled(true); // Включаю обработку через DMP датчик (позволяет ускорить работу)
    Serial.println(F("Включаю прерывания.")); // Внешнее прерывание ардуино 0

    MPUstatus = mpu.getIntStatus(); // Получаю статус DMP датчика (статус содержит инфу о состоянии загрузки данных)

    PackSize = mpu.dmpGetFIFOPacketSize(); // Получаю инфу о размере пакета FIFO(FIFO - буфер где временно хранятся данные )

  }
  else
  {
    Serial.println(F("Ошибка инициализации DMP, код ошибки = "));
    Serial.println(StatDev);
  }
  MPUstatus = mpu.getIntStatus();
  PackSize = mpu.dmpGetFIFOPacketSize();
  mpu.setDMPEnabled(true);
  Serial.println(F("Калибрую датчик..."));
  //Xa = int16_t getXAccelOffset();
  mpu.setXGyroOffset(mpu.getXGyroOffset());
  mpu.setYGyroOffset(mpu.getYGyroOffset());
  mpu.setZGyroOffset(mpu.getZGyroOffset());
  mpu.setXAccelOffset(mpu.getXAccelOffset());
  mpu.setYAccelOffset(mpu.getYAccelOffset());
  mpu.setZAccelOffset(mpu.getZAccelOffset()); // Получаю оффскеты актуального положения датчика и принимаю их за 0
  Serial.println(F("Датчик откалиброван."));
    //Serial.println(mpuPitch);
    //Serial.print(F("  "));
    //Serial.println(mpuRoll);
    //Serial.print(F("  "));
    //Serial.println(mpuYaw);

      
}


void loop()
{
  MPUstatus = mpu.getIntStatus(); // Получаем данные Int_Status
  FIFOcount = mpu.getFIFOCount(); // Получаю актуальное количество FIFO

  if ((MPUstatus & 0x10) || FIFOcount == 1024)
  {
    mpu.resetFIFO();
    Serial.println(F("Буфер переполнен, вынужденная очистка."));
    Serial.println(FIFOcount);
    Serial.println(MPUstatus);
  }
  // если бит 0х10 установлен, значит DMP выполнил задачу и готов обработать новые 
  // данные. Если FIFO равен 1024 значит буфер переполнен и нужна очистка
  if (MPUstatus & 0x02)
  {
    if (FIFOcount < PackSize) // проверка на правильность чтения данных
      return;

    mpu.getFIFOBytes(FIFObuf, PackSize);

    FIFOcount -= PackSize; // Отслежисание количество FIFO, если доступно больше 1 пакета !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

    //mpu.resetFIFO(); // очистка буфера

    mpu.dmpGetQuaternion(&q, FIFObuf);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity); // Вычисление углов Эйлера !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    mpuPitch = ypr[PITCH] * 180 / M_PI;
    mpuRoll = ypr[ROLL] * 180 / M_PI;
    mpuYaw  = ypr[YAW] * 180 / M_PI;

    mpu.resetFIFO(); // очистка буфера

    Serv1.write(-mpuRoll + 90); // первая ось со своей парой
    Serv2.write(mpuRoll + 90); // нет второй оси!!!!!!!!!!!!!!!!!!!!!
    Serv3.write(-mpuPitch + 90);
    Serv4.write(mpuPitch + 90);

    mpu.resetFIFO(); // очистка буфера

    float c = Serv1.read();
    Serial.println(c);

  }
  
  //a++;
  //Serial.println(a);
  //if (a >= 15000)
  //{
  //  a = 0;
  //}
  /*FIFOcount = mpu.getFIFOCount(); // Получаю актуальное количество FIFO
  mpu.getFIFOBytes(FIFObuf, PackSize);

  FIFOcount -= PackSize; // Отслежисание количество FIFO, если доступно больше 1 пакета !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

    //mpu.resetFIFO(); // очистка буфера

  mpu.dmpGetQuaternion(&q, FIFObuf);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity); // Вычисление углов Эйлера !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
  mpuPitch = ypr[PITCH] * 180 / M_PI;
  mpuRoll = ypr[ROLL] * 180 / M_PI;
  mpuYaw  = ypr[YAW] * 180 / M_PI;

  mpu.resetFIFO(); // очистка буфера

  Serv1.write(-mpuRoll + 90); // первая ось со своей парой
  Serv2.write(mpuRoll + 90); // нет второй оси!!!!!!!!!!!!!!!!!!!!!
  Serv3.write(-mpuPitch + 90);
  Serv4.write(mpuPitch + 90);

  mpu.resetFIFO(); // очистка буфера
  */
  
}



