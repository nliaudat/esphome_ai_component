import hmac
import io
import math
import os
import re
import time
from urllib.parse import quote

from flask import Flask, Response, request, send_from_directory
from markupsafe import escape
import piexif
import piexif.helper
from PIL import Image
from werkzeug.utils import secure_filename

app = Flask(__name__)

# Configuration
UPLOAD_FOLDER = "uploads"
os.makedirs(UPLOAD_FOLDER, exist_ok=True)

# Reject request bodies larger than this (Flask answers 413). Default 5 MB.
app.config["MAX_CONTENT_LENGTH"] = int(os.environ.get("MAX_UPLOAD_BYTES", 5 * 1024 * 1024))

# Newest images shown per device in the gallery.
GALLERY_LIMIT = int(os.environ.get("GALLERY_LIMIT", 100))

# Every JPEG starts with the SOI marker followed by another marker.
JPEG_MAGIC = b"\xff\xd8\xff"

# Largest image accepted, in pixels (guards against decompression bombs).
MAX_IMAGE_PIXELS = int(os.environ.get("MAX_IMAGE_PIXELS", 4096 * 4096))
Image.MAX_IMAGE_PIXELS = MAX_IMAGE_PIXELS

# Plain decimal number only: rejects "nan", "inf", exponents and signs.
_CONFIDENCE_RE = re.compile(r"\d{1,3}(?:\.\d{1,6})?")

# Mandatory Authentication
API_KEY = os.environ.get("API_KEY")
if not API_KEY:
    raise ValueError(
        "Using this server requires an API_KEY environment variable to be set for security."
    )


def _parse_confidence(raw):
    """Return the confidence as a finite float, or None if it is not a plain number."""
    if not _CONFIDENCE_RE.fullmatch(raw):
        return None
    value = float(raw)  # nosemgrep: nan-injection -- input matched a digits-only regex above
    return value if math.isfinite(value) else None


def _is_valid_jpeg(body):
    """True if body is a complete JPEG that decodes without error.

    The magic-byte check alone accepts truncated or garbage bodies; decoding
    the whole image rejects them before anything is written to disk.
    """
    if not body.startswith(JPEG_MAGIC):
        return False
    try:
        with Image.open(io.BytesIO(body)) as img:
            if img.format != "JPEG":
                return False
            # load() decodes every scan; truncated data raises OSError.
            img.load()
    except Exception:  # PIL raises many types (OSError, SyntaxError, DecompressionBombError...)
        return False
    return True


def _is_authorized(req, allow_basic=False):
    """Constant-time check of the X-Api-Key header or a Bearer token.

    With allow_basic, HTTP Basic auth whose password is the API key is accepted
    too (any username), so a browser can open the gallery with its login prompt.
    """
    client_key = req.headers.get("X-Api-Key", "")
    auth_header = req.headers.get("Authorization", "")
    key_ok = hmac.compare_digest(client_key.encode(), API_KEY.encode())
    bearer_ok = hmac.compare_digest(auth_header.encode(), f"Bearer {API_KEY}".encode())
    basic_ok = False
    if allow_basic and req.authorization and req.authorization.type == "basic":
        password = req.authorization.password or ""
        basic_ok = hmac.compare_digest(password.encode(), API_KEY.encode())
    return key_ok or bearer_ok or basic_ok


def _login_required():
    """401 that makes browsers show their login prompt."""
    return Response(
        "Login required", 401, {"WWW-Authenticate": 'Basic realm="ESPHome Data Collector"'}
    )


@app.route("/")
def index():
    if not _is_authorized(request, allow_basic=True):
        return _login_required()

    # Uploads live in one subfolder per device; older setups may have images
    # directly in the uploads folder, shown under "(no device)".
    groups = {}
    for entry in os.scandir(UPLOAD_FOLDER):
        if entry.is_dir():
            groups[entry.name] = [
                f"{entry.name}/{f.name}"
                for f in os.scandir(entry.path)
                if f.is_file() and f.name.endswith(".jpg")
            ]
        elif entry.is_file() and entry.name.endswith(".jpg"):
            groups.setdefault("", []).append(entry.name)

    html = "<h1>Captured Images</h1>"
    if not any(groups.values()):
        html += "<p>No images yet.</p>"
    for device in sorted(groups):
        # Filenames start with collect_<timestamp>, so reverse order is newest first
        images = sorted(groups[device], key=lambda path: path.rsplit("/", 1)[-1], reverse=True)
        if not images:
            continue
        shown = images[:GALLERY_LIMIT]
        # Security: Escape names to prevent XSS, quote them for URLs
        title = escape(device) if device else "(no device)"
        html += f"<h2>{title} <small>({len(shown)} of {len(images)} newest)</small></h2>"
        html += "<div style='display: flex; flex-wrap: wrap; gap: 10px;'>"
        for path in shown:
            url = f"/uploads/{quote(path)}"
            label = escape(path.rsplit("/", 1)[-1])
            html += f"<div style='border: 1px solid #ccc; padding: 5px;'><a href='{url}'><img src='{url}' width='200' loading='lazy'><br>{label}</a></div>"
        html += "</div>"
    return html


@app.route("/uploads/<path:filename>")
def uploaded_file(filename):
    if not _is_authorized(request, allow_basic=True):
        return _login_required()
    return send_from_directory(UPLOAD_FOLDER, filename)


@app.route("/api/upload/<device_id>", methods=["POST"])
def upload(device_id):
    # 1. Mandatory Authentication Check (before touching the filesystem)
    if not _is_authorized(request):
        return "Unauthorized", 401

    # Sanitize device_id to prevent directory traversal
    device_id = secure_filename(device_id)
    if not device_id:
        return "Invalid device id", 400

    # 2. Only accept a complete, decodable JPEG (size is capped by MAX_CONTENT_LENGTH)
    # Written to disk below only after auth, the size cap and this JPEG check.
    body = request.get_data(cache=False)  # nosemgrep: request-data-write
    if not _is_valid_jpeg(body):
        return "Body must be a valid JPEG image", 400

    # Create device specific folder
    device_folder = os.path.join(UPLOAD_FOLDER, device_id)
    os.makedirs(device_folder, exist_ok=True)

    try:
        # Extract headers provided by ESPHome Data Collector
        # Security: sanitize headers used in file paths
        raw_value = request.headers.get("X-Meter-Value", "unknown")
        value = secure_filename(raw_value)

        conf = request.headers.get("X-Meter-Confidence", "0.0")

        # Create a descriptive filename
        # Format: collect_{timestamp}_{value}_{confidence}.jpg
        timestamp = int(time.time())
        conf_val = _parse_confidence(conf)
        if conf_val is not None:
            filename = f"collect_{timestamp}_{value}_{conf_val:.2f}.jpg"
        else:
            # Fallback for non-numeric confidence, ensuring safety
            safe_conf = secure_filename(conf)[:16] or "unknown"
            filename = f"collect_{timestamp}_{value}_{safe_conf}.jpg"

        filepath = os.path.join(device_folder, filename)

        # Save the validated JPEG body
        with open(filepath, "wb") as f:
            f.write(body)

        print(f"Saved {filepath} (Value: {value}, Conf: {conf_val})")

        # Inject Metadata if present
        metadata_json = request.headers.get("X-Meter-Json")
        if metadata_json:
            try:
                # Prepare EXIF data
                exif_dict = {
                    "0th": {},
                    "Exif": {},
                    "GPS": {},
                    "1st": {},
                    "thumbnail": None,
                }

                # UserComment expects specific encoding. piexif helper handles it.
                # Ensure the string is proper JSON or at least a string
                user_comment = piexif.helper.UserComment.dump(metadata_json)
                exif_dict["Exif"][piexif.ExifIFD.UserComment] = user_comment

                exif_bytes = piexif.dump(exif_dict)
                piexif.insert(exif_bytes, filepath)
                print(f"Injected EXIF metadata into {filename}")
            except Exception as e:
                print(f"Failed to inject EXIF: {e}")

        return "OK", 200

    except Exception as e:
        # Security: Log error internally, do not expose details to client
        print(f"Error saving upload: {e}")
        return "Internal Server Error", 500


if __name__ == "__main__":
    # Local runs listen on localhost only. The Docker image sets HOST=0.0.0.0
    # so the published port / host network can reach the server.
    app.run(host=os.environ.get("HOST", "127.0.0.1"), port=int(os.environ.get("PORT", 5123)))
