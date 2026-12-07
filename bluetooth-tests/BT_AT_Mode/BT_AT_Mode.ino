// Basic Bluetooth test sketch 5a for the Arduino Mega.
// AT mode using button switch
// HC-05 with EN pin and button switch
//
// Uses Serial with the host computer and Serial1 for communication with the Bluetooth module
//
//  Pins
//  BT VCC to Arduino 5V out. Disconnect before running the sketch
//  BT GND to Arduino GND
//  BT RX (through a voltage divider) to Arduino TX1 (pin 18)
//  BT TX to Arduino RX1 (pin 19) (no voltage divider needed)
//
// When a command is entered into the serial monitor on the computer,
// the Arduino relays it to the Bluetooth module and displays the result.
//

char serialByte = '0';
const byte LEDPIN = 13;

void setup()
{
    pinMode(LEDPIN, OUTPUT);

    // communication with the host computer
    Serial.begin(9600);

    Serial.println("Do not power the BT module");
    Serial.println(" ");
    Serial.println("On the BT module, press the button switch (keep pressed) and at the same time power the BT module");
    Serial.println("The LED on the BT module should now flash on/off every 2 seconds");
    Serial.println("Can now release the button switch on the BT module");
    Serial.println(" ");
    Serial.println("After entering AT mode, type 1 and hit send");
    Serial.println(" ");

    // wait for the user to type "1" in the serial monitor (USB, not the BT module)
    while (serialByte != '1')
    {
        if (Serial.available()) { serialByte = Serial.read(); }
    }

    // throw away anything else that came with the "1" (e.g. CR/LF line endings)
    delay(50);
    while (Serial.available()) { Serial.read(); }

    // communication with the BT module on Serial1 (HC-05 AT mode is always 38400)
    Serial1.begin(38400);

    // LED to show we have started the serial channels
    digitalWrite(LEDPIN, HIGH);

    Serial.println(" ");
    Serial.println("AT mode.");
    Serial.println("Remember to set Both NL & CR in the serial monitor.");
    Serial.println("The HC-05 accepts commands in both upper case and lower case");
    Serial.println(" ");
}

void loop()
{
    // listen for communication from the BT module and write it to the serial monitor
    if (Serial1.available()) { Serial.write(Serial1.read()); }

    // listen for user input and send it to the HC-05
    if (Serial.available()) { Serial1.write(Serial.read()); }
}
