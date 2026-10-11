import socket
import time

# IP и порт ESP32 (мы задали статический IP 10.42.0.100)
ESP32_IP = "10.42.0.100"
ESP32_PORT = 3333

def receive_data():
    while True:
        try:
            # Создаём TCP-сокет
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            print(f"Подключение к {ESP32_IP}:{ESP32_PORT}...")
            sock.connect((ESP32_IP, ESP32_PORT))
            
            # Получаем данные (максимум 1024 байта)
            data = sock.recv(1024).decode('utf-8')
            print(f"Получено: {data}")
            
            sock.close()
            print("Соединение закрыто")
            
        except ConnectionRefusedError:
            print("ESP32 не отвечает. Проверьте, включена ли плата и запущен ли сервер.")
        except Exception as e:
            print(f"Ошибка: {e}")
        
        # Пауза 5 секунд перед следующим подключением
        time.sleep(5)

if __name__ == "__main__":
    receive_data()
