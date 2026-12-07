// Bluetooth wireless test for the Arduino Nano + HC-05 (normal/data mode, NOT AT mode)
//
// The Nano has ONE serial port, shared by USB and the HC-05:
//  BT VCC to Nano 5V (e.g. ICSP header pin 2)
//  BT GND to Nano GND
//  BT TXD to Nano D0 (RX)   <- UNPLUG this wire while uploading over USB
//  BT RXD (through a voltage divider) to Nano D1 (TX)
//
// Every line received (from Bluetooth or USB) is answered with "Got: <line>".
// Use the Bluetooth COM port (COM10) OR the USB port, not both at once.

const byte LEDPIN = 13;
const long SERIAL_BAUD = 9600;   // must match the HC-05's data-mode speed

String line = "";

void setup()
{
    pinMode(LEDPIN, OUTPUT);
    Serial.begin(SERIAL_BAUD);
    Serial.println("Nano Bluetooth test ready.");
}

void loop()
{
    while (Serial.available())
    {
        char c = Serial.read();
        digitalWrite(LEDPIN, !digitalRead(LEDPIN));   // flicker LED on incoming data

        if (c == '\n' || c == '\r')
        {
            if (line.length() > 0)
            {
                Serial.print("Got: ");
                Serial.println(line);
                line = "";
            }
        }
        else
        {
            line += c;
        }
    }
}
