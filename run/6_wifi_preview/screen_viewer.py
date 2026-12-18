import queue
import socket
import threading
import tkinter as tk

PORT = 8086
WIDTH, HEIGHT = 128, 160
HEADER = bytes.fromhex("AA 02 60 08 80 00 A0 00")
FRAME_SIZE = WIDTH * HEIGHT * 2

def listen(events):
    try:
        with socket.socket() as server:
            server.bind(("0.0.0.0", PORT))
            server.listen(1)
            while True:
                events.put(("status", f"Listening on TCP {PORT}. Reset the car."))
                connection, peer = server.accept()
                with connection:
                    events.put(("status", f"Connected: {peer[0]}. Waiting for image frames."))
                    buffer = bytearray()
                    while chunk := connection.recv(32768):
                        buffer.extend(chunk)
                        while True:
                            start = buffer.find(HEADER)
                            if start < 0:
                                del buffer[:-(len(HEADER) - 1)]
                                break
                            del buffer[:start]
                            end = len(HEADER) + FRAME_SIZE
                            if len(buffer) < end:
                                break
                            events.put(("frame", bytes(buffer[len(HEADER):end])))
                            del buffer[:end]
    except OSError as error:
        events.put(("status", f"TCP {PORT}: {error}"))

def decode_rgb565(frame):
    rgb = bytearray(WIDTH * HEIGHT * 3)
    for index, (high, low) in enumerate(zip(frame[0::2], frame[1::2])):
        red = high >> 3
        green = ((high & 7) << 3) | (low >> 5)
        blue = low & 31
        offset = index * 3
        rgb[offset] = (red << 3) | (red >> 2)
        rgb[offset + 1] = (green << 2) | (green >> 4)
        rgb[offset + 2] = (blue << 3) | (blue >> 2)
    return rgb


def main():
    events = queue.SimpleQueue()
    window = tk.Tk()
    window.title("run/6 TFT preview")
    label = tk.Label(window)
    label.pack(padx=12, pady=12)
    status = tk.Label(window, text="Starting...")
    status.pack(padx=12, pady=(0, 12))

    def update():
        frame = None
        while not events.empty():
            kind, value = events.get()
            if kind == "status":
                status.config(text=value)
                frame = None
            else:
                frame = value
        if frame is not None:
            rgb = decode_rgb565(frame)
            ppm = f"P6\n{WIDTH} {HEIGHT}\n255\n".encode() + rgb
            label.image = tk.PhotoImage(data=ppm, format="PPM").zoom(3)
            label.config(image=label.image)
            status.config(text=f"Receiving {WIDTH} × {HEIGHT} RGB565 frames")
        window.after(40, update)

    threading.Thread(target=listen, args=(events,), daemon=True).start()
    window.after(40, update)
    window.mainloop()

if __name__ == "__main__":
    main()

