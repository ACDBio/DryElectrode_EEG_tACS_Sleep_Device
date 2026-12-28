#!/bin/bash

# --- НАСТРОЙКИ ---
CONTAINER_NAME="ollama-local"
PORT="11434"
# Путь к вашей модели на хосте
HOST_MODEL_DIR="/data/models/Qwen-122B-A10B-GGUF/Q4_K_M"
# Имя файла первой части GGUF
GGUF_FILE="Qwen3.5-122B-A10B-Q4_K_M-00001-of-00003.gguf"
# Имя модели, которое требует ваша программа
OLLAMA_MODEL_NAME="llama3" 
# Размер контекста
CONTEXT_SIZE=16384
# ------------------

show_status() {
    if [ "$(docker ps -aq -f name=^${CONTAINER_NAME}$)" ]; then
        if [ "$(docker ps -q -f name=^${CONTAINER_NAME}$)" ]; then
            echo -e "\e[32m[СТАТУС] Контейнер $CONTAINER_NAME РАБОТАЕТ на порту $PORT.\e[0m"
            echo "Доступная модель в Ollama:"
            docker exec -it $CONTAINER_NAME ollama list
        else
            echo -e "\e[31m[СТАТУС] Контейнер $CONTAINER_NAME СУЩЕСТВУЕТ, но ОСТАНОВЛЕН.\e[0m"
        fi
    else
        echo -e "\e[33m[СТАТУС] Контейнер $CONTAINER_NAME не создан.\e[0m"
    fi
}

start_ollama() {
    echo "Проверка контейнера..."
    
    # 1. Запуск контейнера, если он не запущен
    if [ ! "$(docker ps -q -f name=^${CONTAINER_NAME}$)" ]; then
        if [ "$(docker ps -aq -f name=^${CONTAINER_NAME}$)" ]; then
            echo "Запуск существующего контейнера..."
            docker start $CONTAINER_NAME
        else
            echo "Создание и запуск нового контейнера Ollama..."
            # Запускаем Ollama с поддержкой всех GPU и монтируем папку с моделями
            docker run -d \
                --name $CONTAINER_NAME \
                --gpus all \
                --restart unless-stopped \
                -v ollama_data:/root/.ollama \
                -v "$HOST_MODEL_DIR:/models" \
                -p ${PORT}:11434 \
                ollama/ollama:latest
            
            echo "Ожидание запуска API Ollama..."
            until curl -s http://localhost:${PORT}/api/tags > /dev/null; do
                sleep 2
            done
        fi
    else
        echo "Контейнер уже запущен."
    fi

    # 2. Регистрация вашей GGUF модели внутри Ollama под именем "llama3"
    echo "Проверка наличия модели '$OLLAMA_MODEL_NAME' в Ollama..."
    if ! docker exec -it $CONTAINER_NAME ollama list | grep -q "$OLLAMA_MODEL_NAME"; then
        echo "Регистрация модели $OLLAMA_MODEL_NAME из GGUF файла..."
        
        # Создаем Modelfile "на лету" и передаем его в Ollama
        docker exec -i $CONTAINER_NAME ollama create $OLLAMA_MODEL_NAME -f - <<EOF
FROM /models/$GGUF_FILE
PARAMETER num_ctx $CONTEXT_SIZE
# Ollama автоматически включает Flash Attention для поддерживаемых карт
EOF
        echo -e "\e[32mМодель $OLLAMA_MODEL_NAME успешно создана!\e[0m"
    else
        echo "Модель '$OLLAMA_MODEL_NAME' уже зарегистрирована и готова к работе."
    fi
    
    show_status
}

stop_ollama() {
    if [ "$(docker ps -q -f name=^${CONTAINER_NAME}$)" ]; then
        echo "Остановка контейнера $CONTAINER_NAME..."
        docker stop $CONTAINER_NAME
        echo -e "\e[32mКонтейнер остановлен.\e[0m"
    else
        echo "Контейнер уже остановлен или не существует."
    fi
}

# Выбор действия
case "$1" in
    start)
        start_ollama
        ;;
    stop)
        stop_ollama
        ;;
    status)
        show_status
        ;;
    restart)
        stop_ollama
        sleep 2
        start_ollama
        ;;
    *)
        echo "Использование: $0 {start|stop|status|restart}"
        exit 1
esac