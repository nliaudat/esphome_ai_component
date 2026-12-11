FROM python:3.12-slim

# UID/GID of the user the server runs as. Match them to the owner of the
# host folder mounted for uploads (see docker-compose.yml / README).
ARG PUID=1000
ARG PGID=1000

# PGID may already exist in the base image (e.g. 100 = "users", the Synology
# default): reuse that group instead of failing. The user is referred to by
# numeric IDs below so the existing group's name does not matter.
RUN set -eu; \
    if ! getent group "${PGID}" >/dev/null; then groupadd --gid "${PGID}" app; fi; \
    useradd --uid "${PUID}" --gid "${PGID}" --non-unique --no-create-home \
        --shell /usr/sbin/nologin app

WORKDIR /app

COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY app.py .

# Create uploads directory owned by the unprivileged user
RUN mkdir -p uploads && chown "${PUID}:${PGID}" uploads

# Inside the container the server must listen on all interfaces so the
# published port (or host networking) can reach it.
ENV HOST=0.0.0.0 \
    PORT=5123

# Expose the configured port
EXPOSE 5123

# Never run as root
USER app

# Run the application
CMD ["python", "app.py"]
