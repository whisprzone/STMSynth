
import keyboard
import serial
import time

# detects keypresses and maps them to notes
# sends the notes over serial to the stm32
# when a key is pressed it sends 2 bytes: 0x90 <note>
# when a key is released it sends 2 bytes: 0x80 <note>

KEY_TO_NOTE = {
    'a': 60,
    'w': 61,
    's': 62,
    'e': 63,
    'd': 64,
    'f': 65,
    't': 66,
    'g': 67,
    'y': 68,
    'h': 69,
    'u': 70,
    'j': 71,
    'k': 72,
    '1': 0,
    '2': 1,
    '3': 2,
    '4': 3
}

ser = serial.Serial("COM3", 115200, write_timeout=0.1)

pressed_keys = set()

print("Synthesizer ready. Press ESC to exit.", flush=True)

try:
    while True:
        event = keyboard.read_event()
        key = event.name

        if key == 'esc' and event.event_type == 'down':
            break

        if key not in KEY_TO_NOTE:
            print('key not valid')
            continue

        note = KEY_TO_NOTE[key]

        if event.event_type == 'down'and key not in pressed_keys:
            pressed_keys.add(key)
            try:
                ser.write(bytes([0x90, note, 100]))
            except:
                print("serial write timed out...")
            print(f"Pressed: {key} | Note: {note}")

        elif event.event_type == 'up' and key in pressed_keys:
            pressed_keys.remove(key)
            try:
                ser.write(bytes([0x80, note, 0]))
            except:
                print("serial write timed out...")
            print(f"Released: {key} | Note: {note}")

finally:
    # sends note off messages for all remaining keys in pressed_keys
    for key in pressed_keys:
        ser.write(bytes([0x80, KEY_TO_NOTE[key], 0]))

    ser.close()
    print("Exited.")
    
