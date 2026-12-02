import socket
import wave

server = socket.socket()
server.bind(("0.0.0.0", 5000))
server.listen(1)

print("waiting...")

conn, addr = server.accept()
print("connected:", addr)

audio_data = b""
try:
    while True:
        data = conn.recv(4096)
        
        if not data:
            break
        audio_data += data
        print(len(data))
    
except ConnectionResetError:
    print("client disconnected")

    
    

print("received:", len(audio_data))
wf = wave.open("test.wav", "wb")
wf.setnchannels(1)
wf.setsampwidth(2)
wf.setframerate(16000)
wf.writeframes(audio_data)
wf.close()

print("saved")

import speech_recognition as sr

r = sr.Recognizer()

with sr.AudioFile("test.wav") as source:
    audio = r.record(source)

try:
    text = r.recognize_google(audio, language="ko-KR")
    print("STT result:", text)

except Exception as e:
    print("STT failed:", e)
