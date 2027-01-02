# Build from the repository's root: the server ships the sample models.
#   docker build -f tools/autoconfig_server/Dockerfile -t autoconfig-server .
FROM python:3.12-slim
WORKDIR /app
COPY tools/autoconfig_server/requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY tools/autoconfig_server/app.py tools/autoconfig_server/search.py ./
COPY samples/models/meternet_finder_uint8.tflite samples/models/meternet_updown_uint8.tflite samples/models/meternet_digitbox_uint8.tflite models/
USER 1000
EXPOSE 5124
CMD ["gunicorn", "--bind", "0.0.0.0:5124", "--workers", "1", "--threads", "4", "--timeout", "60", "app:create_app()"]
