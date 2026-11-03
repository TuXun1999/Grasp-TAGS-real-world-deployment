"""Per-stream freshness guards; receiving a frameset does not make it fresh."""
class Freshness:
    def __init__(self, max_age_s=5):
        self.max_age_ns=int(max_age_s*1e9)
        self.last={}
    def observe(self,name,info,ready_ns):
        number=info['frame_number'];stamp=info['timestamp_ms']
        previous=self.last.get(name)
        if previous is None:
            self.last[name]=(number,stamp,ready_ns)
        elif number!=previous[0]:
            if number<previous[0] or stamp<=previous[1]:
                raise RuntimeError(f'{name} frame counter/timestamp reversed: previous={previous}, current_number={number}, current_timestamp_ms={stamp}, domain={info.get("timestamp_domain")}, ready_ns={ready_ns}')
            self.last[name]=(number,stamp,ready_ns)
        elif ready_ns-previous[2]>self.max_age_ns:
            raise RuntimeError(f'{name} has no fresh frame for over five seconds')
