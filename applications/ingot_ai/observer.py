"""Read-only file observer used by the existing Isaac bridge. Never controls robots."""
import json
import time
from pathlib import Path
if __package__:
    from .model import AngleModel
else:
    from model import AngleModel

def atomic_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_name(path.name+'.tmp');temp.write_text(json.dumps(data,indent=2,allow_nan=False));temp.replace(path)

class AngleObserver:
    def __init__(self,input_path,output_path,model_path=None,model=None):
        self.input=Path(input_path);self.output=Path(output_path)
        if self.input.resolve()==self.output.resolve():raise ValueError('Input and output paths must differ')
        self.model=model if model is not None else (AngleModel(model_path) if model_path else AngleModel())
        self.next_poll=0.;self.last_status=None;self.last_print=0.

    def poll(self):
        if time.monotonic()<self.next_poll:return None
        self.next_poll=time.monotonic()+.2
        try:
            record=json.loads(self.input.read_text())
            age=time.time()-float(record['timestamp_unix_s'])
            if not 0<=age<=1.0:raise ValueError('Contact frame is stale or future-dated')
            result=self.model.estimate(record);result['source_timestamp_unix_s']=record['timestamp_unix_s']
            result['input_source']=record.get('source','unspecified')
        except (OSError,ValueError,KeyError,TypeError) as error:
            result=dict(status='abstain',reasons=[str(error)],angles_deg=None,position_mm=None,robot_command_issued=False)
        result['timestamp_unix_s']=time.time()
        atomic_json(self.output,result)
        status=(result['status'],tuple(result.get('reasons',[])))
        if status!=self.last_status or time.monotonic()-self.last_print>=1:
            print('[tactile-ai]',json.dumps(result),flush=True);self.last_status=status
            self.last_print=time.monotonic()
        return result
