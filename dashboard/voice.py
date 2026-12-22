"""Board listener controls. The dashboard receives no microphone audio."""
import json
import subprocess

SSH = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
       "-o", "ConnectTimeout=3", "root@192.168.137.100"]
SERVICE = "qst-voice.service"
STATUS = ("if systemctl is-active --quiet qst-voice.service; then "
          "cat /run/qst-voice.json; else echo '{}'; fi")


class Voice:
    def request(self, action="status"):
        cmd = {"pause": "touch /run/qst-voice.pause && ",
               "resume": "rm -f /run/qst-voice.pause && systemctl start qst-voice.service && ",
               "status": ""}[action]
        try:
            data = subprocess.check_output(SSH + [cmd + STATUS], timeout=6, stderr=subprocess.DEVNULL)
            return json.loads(data) or {"mode": "off", "message": "主板监听已停止"}
        except (OSError, ValueError, subprocess.SubprocessError):
            return {"mode": "unknown", "message": "无法确认主板监听状态，请检查连接"}
