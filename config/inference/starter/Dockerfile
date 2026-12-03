FROM python:3.12-alpine

WORKDIR /app
COPY server.py .
EXPOSE 8000
HEALTHCHECK --interval=2s --timeout=2s --retries=5 \
    CMD ["python", "-c", "from urllib.request import urlopen; urlopen('http://127.0.0.1:8000/health', timeout=1)"]
CMD ["python", "server.py"]
