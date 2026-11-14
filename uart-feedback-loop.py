import serial
import time

with serial.Serial("/dev/ttyAMA1", 115200, timeout=1) as uart:

    count = 0

    while True:
        message = f"TEST_{count}".encode()

        uart.reset_input_buffer()
        uart.write(message)
        received = uart.read(len(message))

        print("RECEIVED MESSAGE: ", received)

        if received == message:
            print(f"Test {count}: PASS")
        else:
            print(f"Test {count}: FAIL")

        count += 1
        time.sleep(0.5)