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

## Run it on Google Cloud Run

Do these once, yourself:

1. In the [console](https://console.cloud.google.com/), create a project and link a billing account to it.
   Cloud Run has a monthly [free tier](https://cloud.google.com/run/pricing); set a budget alert anyway,
   which warns you but does not stop the charges.
2. Install the CLI (`winget install Google.CloudSDK`), open a new terminal and run `gcloud auth login`.

Then, with Docker running, from the repository's root:

```powershell
.\tools\autoconfig_server\deploy_cloud_run.ps1 -Project your-project-id
```

It prints the `https` address for `server_url`, and keeps the `api_key` in `tools/autoconfig_server/.env`.
Add `-Public` to let anyone use the server without a key; `api_key` can then be left out of the device's
configuration. A stranger who keeps the one instance busy uses up the free tier and you pay for the rest.
Deploy again without `-Public` to ask for the key again.

### Fair use of a public server

With `-Public` the server takes 10 searches an hour from one address and 200 a day in all, then answers
429 until time has passed; a device then waits an hour. `FAIR_USE_PER_HOUR` and `FAIR_USE_PER_DAY` change
the limits. The counts are kept in memory, so a restart of the server forgets them. The limits bound the
searches, not every request someone may throw at the address: keep the budget alert.

Run it again to publish a change. After a successful deployment it deletes this service's older images,
which would count towards Artifact Registry's storage; to go back, deploy an older commit again. The first request after a quiet time waits a few seconds for the
server to start. Your meter's picture goes to Google's servers; the server keeps it in memory only and
drops it after the search.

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
