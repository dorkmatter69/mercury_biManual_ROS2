FROM python:3.11-slim
WORKDIR /app
COPY apps/api/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY apps/api/main.py /app/apps/api/main.py
COPY demos /app/demos
COPY scripts /app/scripts
COPY experiments /app/experiments
WORKDIR /app/apps/api
ENV PHYSICAL_AI_ROOT=/app
CMD ["uvicorn", "main:app", "--host", "0.0.0.0", "--port", "8000"]
