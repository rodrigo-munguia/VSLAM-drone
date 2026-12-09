# Batch dataset sync (SharePoint → local)

**Destination:** `/media/rmung/DATA/ros2-uav-slam-datasets-20261207/`

SoftServe often **blocks rclone** (“needs admin approval”) because it uses a third-party OAuth app. Use one of the paths below instead.

---

## Option A — Browser cookies + Python (recommended on Linux)

Uses your **normal browser login** (no new app consent). Works after device enrollment in Firefox/Chrome.

### 1. Sign in to SharePoint

Open the dataset folder in **Firefox or Chrome** on this machine (enrolled device). Confirm you can see the files.

### 2. Export cookies

- **Firefox:** install extension [“cookies.txt”](https://addons.mozilla.org/firefox/addon/cookies-txt/) → export for `softserveinc.sharepoint.com`.
- **Chrome:** extension “Get cookies.txt LOCALLY” → export same host.

Save as:

```text
~/.config/sharepoint_cookies.txt
```

```bash
mkdir -p ~/.config
chmod 600 ~/.config/sharepoint_cookies.txt
```

Re-export when downloads start failing with HTTP 401/403.

### 3. Resumable batch download

```bash
cd ~/DEV/projects/EKF-MonoSLAM-Range-To-Base

# List datasets and files
python3 tools/dataset_sync/download_sharepoint_cookies.py --list-only

# Download all (one top-level folder at a time; safe to stop and re-run)
python3 tools/dataset_sync/download_sharepoint_cookies.py

# Single dataset folder
python3 tools/dataset_sync/download_sharepoint_cookies.py --only NAME_OF_FOLDER
```

Partial files use `*.part` and **HTTP Range** resume. Finished files are skipped when size matches SharePoint.

---

## Option B — OneDrive / SharePoint sync (no scripting)

On a **Windows or Mac** machine where OneDrive is allowed:

1. Open the library in the browser → **Sync** (adds to OneDrive).
2. Wait for sync (multi-GB).
3. Copy the synced folder to `/media/rmung/DATA/ros2-uav-slam-datasets-20261207/` (USB, `rsync`, SMB, etc.).

Official Microsoft client; no third-party app approval.

---

## Option C — Direct links manifest (partner)

If IT or your partner can publish **HTTPS download URLs** (no SharePoint API):

```text
tools/dataset_sync/manifest_urls.txt
```

```bash
./tools/dataset_sync/download_manifest_aria2.sh
```

(`aria2c -c` resumes each file.)

---

## Option D — rclone (only if IT approves the app)

If admin approves rclone or you register an enterprise app:

```bash
export PATH="$HOME/.local/bin:$PATH"
./tools/dataset_sync/setup_and_list.sh
./tools/dataset_sync/download_sharepoint_batch.sh
```

---

## Disk space

```bash
df -h /media/rmung/DATA
```