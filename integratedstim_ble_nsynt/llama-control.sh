#!/bin/bash

# --- НАСТРОЙКИ ---
LLAMA_CONTAINER="llama-local"
PROXY_CONTAINER="llama-ollama-bridge"
PORT_LLAMA="8080"
PORT_OLLAMA="11434"
PROXY_DIR="/tmp/llama-ollama-bridge"
# ------------------

create_proxy_code() {
    mkdir -p "$PROXY_DIR"
    cat << 'EOF' > "$PROXY_DIR/proxy.py"
import json
import requests
from flask import Flask, request, Response

app = Flask(__name__)
LLAMA_SERVER = "http://host.docker.internal:8080"

@app.route('/api/generate', methods=['POST'])
def generate():
    data = request.get_json(force=True) or {}
    prompt = data.get('prompt', '')
    stream = data.get('stream', True)

    llama_req = {
        "prompt": prompt,
        "stream": stream,
    }
    
    options = data.get('options', {})
    if 'temperature' in options: llama_req['temperature'] = options['temperature']
    if 'top_p' in options: llama_req['top_p'] = options['top_p']
    if 'num_predict' in options: llama_req['n_predict'] = options['num_predict']

    try:
        res = requests.post(f"{LLAMA_SERVER}/completion", json=llama_req, stream=stream)
    except Exception as e:
        return {"error": f"Не удалось связаться с llama.cpp: {str(e)}"}, 500

    if stream:
        def generate_stream():
            for line in res.iter_lines():
                if line:
                    decoded = line.decode('utf-8').strip()
                    if decoded.startswith("data: "):
                        decoded = decoded[6:]
                    try:
                        llama_json = json.loads(decoded)
                        ollama_json = {
                            "model": "llama3",
                            "response": llama_json.get("content", ""),
                            "done": llama_json.get("stop", False)
                        }
                        yield json.dumps(ollama_json) + "\n"
                    except Exception:
                        pass
        return Response(generate_stream(), mimetype='application/x-ndjson')
    else:
        try:
            llama_json = res.json()
            ollama_json = {
                "model": "llama3",
                "response": llama_json.get("content", ""),
                "done": True
            }
            return Response(json.dumps(ollama_json), mimetype='application/json')
        except Exception as e:
            return {"error": f"Неверный ответ от llama.cpp: {str(e)}"}, 500

@app.route('/api/tags', methods=['GET'])
def tags():
    return {
        "models": [
            {
                "name": "llama3",
                "model": "llama3",
                "details": {
                    "format": "gguf",
                    "family": "llama"
                }
            }
        ]
    }

@app.route('/api/show', methods=['POST'])
def show():
    return {
        "modelfile": "# Proxy to llama.cpp Qwen",
        "parameters": "",
        "template": ""
    }

if __name__ == '__main__':
    app.run(host='0.0.0.0', port=11434)
EOF
}

start_all() {
    echo "=== 1. Запуск вашего оригинального Llama.cpp ==="
    if [ "$(docker ps -aq -f name=^${LLAMA_CONTAINER}$)" ]; then
        echo "Перезапуск существующего контейнера $LLAMA_CONTAINER..."
        docker stop $LLAMA_CONTAINER && docker rm $LLAMA_CONTAINER
    fi

    # ВАШ ОРИГИНАЛЬНЫЙ ЗАПУСК
    docker run -d --name $LLAMA_CONTAINER \
      --gpus all \
      --restart unless-stopped \
      -v /data/models/Qwen-122B-A10B-GGUF/Q4_K_M:/models \
      -p ${PORT_LLAMA}:8080 \
      ghcr.io/ggml-org/llama.cpp:server-cuda \
      -m /models/Qwen3.5-122B-A10B-Q4_K_M-00001-of-00003.gguf \
      -ngl 99 \
      -c 16384 \
      --flash-attn on \
      --cache-type-k q8_0 \
      --cache-type-v q8_0 \
      --tensor-split 24,18,20,24 \
      --host 0.0.0.0 \
      --port 8080

    echo "=== 2. Ожидание загрузки 80 ГБ модели в GPU ==="
    echo "Проверяем статус готовности GPU..."
    
    # Ждем, пока API /health вернет статус "ok" (без пробелов)
    while true; do
        # Получаем статус, удаляем пробелы для надежности парсинга
        STATUS=$(curl -s http://localhost:${PORT_LLAMA}/health | tr -d '[:space:]')
        
        if echo "$STATUS" | grep -q '"status":"ok"'; then
            echo -e "\n\e[32m[УСПЕХ] Модель полностью загружена в видеопамять!\e[0m"
            break
        elif [ ! "$(docker ps -q -f name=^${LLAMA_CONTAINER}$)" ]; then
            echo -e "\n\e[31m[ОШИБКА] Контейнер llama.cpp упал! Выполните 'docker logs $LLAMA_CONTAINER'\e[0m"
            exit 1
        else
            echo -n "."
            sleep 5
        fi
    done

    echo "=== 3. Запуск адаптера API Ollama ==="
    create_proxy_code

    if [ "$(docker ps -aq -f name=^${PROXY_CONTAINER}$)" ]; then
        docker stop $PROXY_CONTAINER && docker rm $PROXY_CONTAINER
    fi

    docker run -d --name $PROXY_CONTAINER \
      --restart unless-stopped \
      --add-host=host.docker.internal:host-gateway \
      -p ${PORT_OLLAMA}:11434 \
      -v "$PROXY_DIR:/app" \
      -w /app \
      python:3.11-slim \
      sh -c "pip install flask requests && python proxy.py"

    echo -e "\n\e[32m[ГОТОВО] Все системы запущены и синхронизированы!\e[0m"
    echo "Мост Ollama API готов принимать запросы на: http://localhost:$PORT_OLLAMA"
}

stop_all() {
    echo "Остановка контейнеров..."
    docker stop $LLAMA_CONTAINER $PROXY_CONTAINER 2>/dev/null
    docker rm $LLAMA_CONTAINER $PROXY_CONTAINER 2>/dev/null
    rm -rf "$PROXY_DIR"
    echo -e "\e[32mВсе контейнеры остановлены.\e[0m"
}

case "$1" in
    start)
        start_all
        ;;
    stop)
        stop_all
        ;;
    restart)
        stop_all
        sleep 2
        start_all
        ;;
    *)
        echo "Использование: $0 {start|stop|restart}"
        exit 1
esac