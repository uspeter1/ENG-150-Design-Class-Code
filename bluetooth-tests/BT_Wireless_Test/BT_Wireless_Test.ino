// Bluetooth wireless test for the Arduino Mega + HC-05 (normal/data mode, NOT AT mode)
//
//  Pins
//  BT VCC to Arduino 5V
//  BT GND to Arduino GND
//  BT RX (through a voltage divider) to Arduino TX1 (pin 18)
//  BT TX to Arduino RX1 (pin 19)
//
// Power the HC-05 normally (do NOT hold the button). Its LED should blink fast.
// Connect from the PC on the Bluetooth COM port (COM8). The LED changes to a double-blink.
//
// - Anything received over Bluetooth is printed on the USB serial monitor (COM4)
//   and echoed back over Bluetooth as "Got: ..." so the sender sees it arrived.
// - Anything typed in the USB serial monitor is sent out over Bluetooth.

const byte LEDPIN = 13;
const unsigned long HC05_BAUD = 9600;   // HC-05 default data-mode speed

String line = "";

void setup()
{
    pinMode(LEDPIN, OUTPUT);

    Serial.begin(9600);           // USB to PC (COM4)
    Serial1.begin(HC05_BAUD);     // HC-05

    Serial.println("Bluetooth wireless test ready.");
    Serial1.println("Hello from the Mega!");
}

void loop()
{
    // Bluetooth -> USB, plus echo back over Bluetooth once a full line arrives
    while (Serial1.available())
    {
        char c = Serial1.read();
        digitalWrite(LEDPIN, !digitalRead(LEDPIN));   // flicker LED on incoming data

        if (c == '\n' || c == '\r')
        {
            if (line.length() > 0)
            {
                Serial.print("BT received: ");
                Serial.println(line);
                Serial1.print("Got: ");
                Serial1.println(line);
                line = "";
            }
        }
        else
        {
            line += c;
        }
    }

    // USB -> Bluetooth
    while (Serial.available())
    {
        Serial1.write(Serial.read());
    }
}
