"""
Log diagnostico del planner, indipendente da ROS.

Scrive un file JSON Lines per sessione, un record per riga, con flush a ogni scrittura:
se il nodo viene interrotto i record gia' scritti restano leggibili.

Record:
  {"type": "session", ...}  parametri all'avvio
  {"type": "plan", ...}     ogni replan: input completi (frame veicolo), seed, output, tempi.
                            Con gli stessi input e seed RRTStar ricostruisce lo stesso piano offline.
  {"type": "tick", ...}     10 Hz: posa (asse posteriore; CoG nei log prima del 2026-11-19) e
                            velocita' dell'auto, ultimo comando di controllo.

Con input, seed e parametri registrati, ogni piano si ricostruisce offline.
I float sono scritti con la precisione piena di json (repr): il replay e' esatto.
"""
import json
import os
import time


class PlanLogger:
    def __init__(self, log_dir: str, prefix: str = 'rrt'):
        log_dir = os.path.expanduser(log_dir)
        os.makedirs(log_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.path = os.path.join(log_dir, f'{prefix}_{stamp}.jsonl')
        self._f = open(self.path, 'a', encoding='utf-8')

    def write(self, record_type: str, **fields):
        fields['type'] = record_type
        self._f.write(json.dumps(fields, separators=(',', ':')) + '\n')
        self._f.flush()

    def close(self):
        if not self._f.closed:
            self._f.close()
