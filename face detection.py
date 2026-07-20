import matplotlib
matplotlib.use("TkAgg")
import cv2
import matplotlib.pyplot as plt
import numpy as np

cap = cv2.VideoCapture(0)

face_cascade = cv2.CascadeClassifier(
    cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
)

plt.ion()
fig, ax = plt.subplots()

frame_count = 0
faces = []

coordinate_text = fig.text(0.02, 0.95, "", verticalalignment = "top", fontsize = 8)

real_width = 14
focal_length = 1598

while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame_count += 1
    if frame_count % 3 == 0:
        #small = cv2.resize(frame, (0, 0), fx = 0.5, fy = 0.5)
        gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
        faces = face_cascade.detectMultiScale(
            gray, scaleFactor = 1.1, minNeighbors = 5
        )

    if len(faces) == 0:
        coordinate_text.set_text("no face detected")
    else:
        coords = ""
        for (x, y, w, h) in faces:
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            coords += f"face: ({x}, {y}) size: {w}x{h}\n"
            distance = (real_width * focal_length) / w
            print(f"w = {w}px   d = {distance:.5f}cm")
        coordinate_text.set_text(coords)

    ax.clear()
    ax.imshow(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    ax.axis("off")
    ax.set_title(f"{len(faces)} face(s) found")
    plt.pause(0.001)

    if not plt.get_fignums():
        break

cap.release()
plt.close()