# View Dragonfly logs

How to run Flight Review on your own PC to view logs from Dragonfly-Autopilot.
Your logs stay on your PC.

Dragonfly support is on the branch `feature/dragonfly-logs`.

## Set up (once)

You need [uv](https://docs.astral.sh/uv/) and about 620 MB of disk space.

```bash
git clone -b feature/dragonfly-logs https://github.com/Vanperdung/flight_review.git
cd flight_review
uv venv .venv
uv pip install -r app/requirements.txt
cd app
../.venv/bin/python setup_db.py
```

## View one log

1. Copy `/LOGS/LOGxxxx.ULG` from the SD card to your PC, for example to `~/logs`.
2. Start the server:

   ```bash
   cd flight_review/app
   ../.venv/bin/python serve.py --address 127.0.0.1 -f ~/logs/LOG0004.ULG
   ```

3. Open the link that the server prints, for example:

   ```
   Open http://localhost:5006/plot_app?log=/home/<user>/logs/LOG0004.ULG
   ```

4. Press `Ctrl+C` to stop the server.

To open the PID analysis page, add `--pid-analysis` to the command.

**Always use `--address 127.0.0.1` together with `-f`.** Without it, anyone on your network can
download any file that your user can read.

## If the server runs on another PC (SSH)

Run this on the PC with the browser, then open the same link there:

```bash
ssh -L 5006:localhost:5006 <user>@<server-ip>
```

## Upload logs in the browser

Start the server without `-f`:

```bash
cd flight_review/app
../.venv/bin/python serve.py --address 127.0.0.1
```

Then open `http://localhost:5006/upload`. The logs are saved in `data/log_files`.

## Run it all the time with Docker

Not tested yet with this fork.

1. In `.env`, set `DOMAIN` to the address that you will open in the browser:

   ```
   DOMAIN=<server-ip>:5006
   ```

2. Start it:

   ```bash
   docker compose -f docker-compose.dev.yml up -d --build
   ```

3. Open `http://<server-ip>:5006`.

There is no login, so only use it on a network that you trust.

To stop it:

```bash
docker compose -f docker-compose.dev.yml down
```

## Problems

| Problem | What to do |
| --- | --- |
| The page opens, but there are no plots | The address in the browser is not allowed. Use `localhost:5006`, or with Docker, set `DOMAIN` in `.env`. |
| The link does not open | Use the link that the server prints. If port 5006 is in use, `-f` takes the next free port. |
| There are no FFT plots | The log rate is too low. Set `LOG_PROFILE` to 9 (default + raw IMU) on the drone and record a new log. |
| `No module named ...` | Use `../.venv/bin/python`, not `python3`. |
