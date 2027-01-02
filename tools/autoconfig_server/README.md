# Autoconfig server (prototype)

Does the search of
[the autoconfig of `meter_reader_tflite`](../../components/meter_reader_tflite/AUTOCONFIG.md)
on a computer instead of on the device: one whole camera picture goes in, and the camera window, the
rotation and one crop zone per wheel come back. It is all Python: `search.py` is a port of the
device's code between its models, and the models are those of `samples/models`.

## Run it on your network

From this folder:

```sh
echo "API_KEY=choose-a-long-key" > .env
docker compose up -d --build
```

Then give the component `server_url: http://<this computer>:5124` and the same `api_key`.

Over plain `http`, the key and the picture cross your network unencrypted. Do not expose the port to
the internet: for a cloud host, use its `https` address. The picture shows your meter, with its serial
number, and what is around it. The server stores nothing.

## API

`POST /api/autoconfig` with the JPEG as the body (at most 2 MB and 1600x1200) and the key in
`X-Api-Key`.

```json
{"version": 1, "ok": true, "frame": [1600, 1200],
 "window": {"x": 908, "y": 460, "width": 480, "height": 128},
 "rotation": 0.0, "zones": [[14, 23, 62, 108], [80, 22, 129, 108]]}
```

A failure is `{"version": 1, "ok": false, "error": "No counter found"}` with status 400, 401, 413 or
422. `GET /health` answers without a key.

## Test without Docker

```sh
python tools/autoconfig_server/test_server.py
```

It needs numpy, Pillow, Flask and ai_edge_litert, and the picture of one meter that it expects in
`components/meter_reader_tflite/images`.

After a change to the device's headers or to `search.py`, check that both still agree:

```sh
python tools/autoconfig_server/test_search.py
```

This one also needs g++: it builds `autoconfig_core.cpp` from the headers.
