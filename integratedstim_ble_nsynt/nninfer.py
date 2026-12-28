import asyncio
import json
import re
import time
import requests
from bleak import BleakClient, BleakScanner

# --- НАСТРОЙКИ ---
BLE_DEVICE_NAME = "ESP32S3-STIM"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e" # Для отправки в ESP
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e" # Для чтения из ESP

OLLAMA_URL = "http://localhost:11434/api/generate"
OLLAMA_MODEL = "llama3"

# Цель эксперимента (передается в LLM)
SESSION_GOAL = "LUCID_DREAMING" # Варианты: LUCID_DREAMING, SUPPRESS_REM

# --- ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ СОСТОЯНИЯ ---
telemetry_buffer = ""
current_state = {
    "is_rem": False,
    "rem_start_time": 0,
    "last_stim_time": 0,
    "last_stim_cmd": "",
    "history": [] # История для обучения LLM (что сработало, а что нет)
}

# --- ВЗАИМОДЕЙСТВИЕ С LLM ---
def generate_stim_command(rem_duration, history, goal):
    """
    Обращается к LLM для генерации нового STIM_CMD на основе истории.
    """
    system_prompt = f"""You are an AI Sleep Hacker. Your goal is: {goal}.
    You control a device that does electrical, auditory, and visual stimulation.
    
    Syntax for commands (joined by __):
    - mode_3 (connect relays)
    - p1f[freq]a[amp_uA]w[0=sine,1=sq,2=tri] (Ch1 Electrostim)
    - p2f[freq]a[amp_uA]w[0,1,2] (Ch2 Electrostim)
    - aud1_beatloud[0-100]_samloud[0-100]_samvoice[0-5]_ff[LeftFreq]fs[RightFreq]_txt[SpeechText]
    - led1pwm[0-255]f[freq]
    - time[seconds] (Duration of stim)
    
    Rules for {goal}:
    If LUCID_DREAMING: Give a noticeable but non-waking stimulus. Use speech text like "You are dreaming".
    If SUPPRESS_REM: Give an annoying stimulus to gently disrupt REM without full awakening.
    
    History of recent stimuli and results:
    {json.dumps(history[-3:], indent=2)}
    
    Current REM duration: {rem_duration} seconds.
    
    Respond ONLY in valid JSON format:
    {{"thought": "Why you chose this setup", "stim_cmd": "mode_3__p1f...__time10"}}
    """

    try:
        response = requests.post(OLLAMA_URL, json={
            "model": OLLAMA_MODEL,
            "prompt": system_prompt,
            "stream": False,
            "format": "json"
        }, timeout=15)
        
        result = response.json()
        data = json.loads(result["response"])
        print(f"\n🤖 [LLM THOUGHT]: {data.get('thought')}")
        return data.get("stim_cmd")
    except Exception as e:
        print(f"LLM Error: {e}")
        # Безопасный фоллбэк
        return "mode_3__aud1_samloud30_samvoice1_txtСпи__time5"

# --- ОБРАБОТКА ТЕЛЕМЕТРИИ И ЛОГИКА ---
async def process_telemetry(client: BleakClient, data_str: str):
    global current_state
    
    # Ищем значения Predicted и Action
    pred_match = re.search(r"Predicted:([\d\.]+)", data_str)
    action_match = re.search(r"Action:(\d+)", data_str)
    
    if not pred_match:
        return
        
    predicted = float(pred_match.group(1))
    action_active = int(action_match.group(1)) if action_match else 0
    
    now = time.time()
    
    # Логика детекции REM (упрощенная, сглаженная)
    is_rem_now = (predicted == 1.0)
    
    # 1. Начало REM
    if is_rem_now and not current_state["is_rem"]:
        current_state["is_rem"] = True
        current_state["rem_start_time"] = now
        print(f"\n🧠 [STATE] REM Phase Started!")
        
    # 2. Конец REM
    elif not is_rem_now and current_state["is_rem"]:
        rem_duration = now - current_state["rem_start_time"]
        current_state["is_rem"] = False
        print(f"\n🧠 [STATE] REM Phase Ended. Duration: {rem_duration:.1f}s")
        
        # Оцениваем результат последнего стимула
        if current_state["last_stim_cmd"]:
            time_since_stim = now - current_state["last_stim_time"]
            success = time_since_stim > 30 # Если REM длился >30с после стимула, значит не разбудили
            
            # Сохраняем в историю для LLM
            current_state["history"].append({
                "cmd": current_state["last_stim_cmd"],
                "rem_survived_seconds": round(time_since_stim, 1),
                "goal_achieved": success if SESSION_GOAL == "LUCID_DREAMING" else not success
            })
            # Очищаем
            current_state["last_stim_cmd"] = ""

    # 3. Триггер для LLM во время REM
    if current_state["is_rem"] and (now - current_state["last_stim_time"] > 60):
        rem_duration = now - current_state["rem_start_time"]
        
        # Если находимся в REM уже 10 секунд - просим LLM придумать STIM_CMD
        if rem_duration > 10:
            print("\n⚙️ [SYSTEM] Triggering LLM for new strategy...")
            # Запоминаем, чтобы не спамить LLM
            current_state["last_stim_time"] = now 
            
            # Асинхронный вызов LLM (чтобы не блочить BLE)
            loop = asyncio.get_event_loop()
            new_cmd = await loop.run_in_executor(None, generate_stim_command, rem_duration, current_state["history"], SESSION_GOAL)
            
            if new_cmd:
                # Отправляем команду 'g' (установка STIM_CMD в ESP32)
                cmd_str = f"g {new_cmd}\n"
                print(f"📡 [BLE TX] Sending: {cmd_str.strip()}")
                await client.write_gatt_char(NUS_RX_UUID, cmd_str.encode('utf-8'))
                
                # Запоминаем для будущей оценки
                current_state["last_stim_cmd"] = new_cmd
                
                # Записываем в лог-файл (jsonl)
                with open("sleep_session_log.jsonl", "a") as f:
                    json.dump({"time": now, "event": "STIM_GENERATED", "cmd": new_cmd, "rem_duration_so_far": rem_duration}, f)
                    f.write("\n")

# --- BLE CALLBACK ---
def notification_handler(client: BleakClient):
    async def callback(sender, data):
        global telemetry_buffer
        try:
            telemetry_buffer += data.decode('utf-8', errors='ignore')
            # Обработка построчно
            while '\n' in telemetry_buffer:
                line, telemetry_buffer = telemetry_buffer.split('\n', 1)
                line = line.strip()
                if line.startswith("Predicted:"):
                    # Логируем сырые данные (опционально, можно отключить для экономии места)
                    with open("raw_telemetry.log", "a") as f:
                        f.write(f"{time.time()},{line}\n")
                    
                    # Передаем в процессор
                    await process_telemetry(client, line)
                else:
                    # Печатаем ответы ESP32 (например отладочные сообщения)
                    if line:
                        print(f"ESP32> {line}")
        except Exception as e:
            print(f"Parse error: {e}")
    return callback

# --- ОСНОВНОЙ ЦИКЛ ---
async def main():
    print("🔍 Сканирование BLE устройств...")
    devices = await BleakScanner.discover()
    esp_device = None
    for d in devices:
        if d.name == BLE_DEVICE_NAME:
            esp_device = d
            break
            
    if not esp_device:
        print(f"❌ Устройство {BLE_DEVICE_NAME} не найдено!")
        return

    print(f"✅ Найдено: {esp_device.name} [{esp_device.address}]. Подключение...")
    
    async with BleakClient(esp_device.address, timeout=20.0) as client:
        print("🔗 Подключено!")
        
        # Подписываемся на уведомления
        await client.start_notify(NUS_TX_UUID, notification_handler(client))
        
        # Отправим команду установки интервала предиктов (проверка связи)
        await client.write_gatt_char(NUS_RX_UUID, b"i 200\n")
        await asyncio.sleep(0.5)
        # Включаем автоматический престим
        await client.write_gatt_char(NUS_RX_UUID, b"j 1\n")
        
        print("🚀 Система SleepAI запущена и слушает устройство. Нажмите Ctrl+C для выхода.")
        
        # Бесконечный цикл поддержки соединения
        try:
            while True:
                await asyncio.sleep(1.0)
                if not client.is_connected:
                    print("❌ Соединение потеряно.")
                    break
        except asyncio.CancelledError:
            pass
        finally:
            await client.stop_notify(NUS_TX_UUID)

if __name__ == "__main__":
    asyncio.run(main())