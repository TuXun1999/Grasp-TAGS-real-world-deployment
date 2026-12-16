from pathlib import Path
from adapters import write_json as atomic_json

class RealSenseControls:
    def __init__(self, device, rs, requested, out):
        self.rs=rs;self.sensor=device.first_color_sensor();self.requested=requested
        self.out=Path(out);self.before={};self.ranges={}
        for name in ['enable_auto_exposure','exposure','gain']:
            option=getattr(rs.option,name)
            if not self.sensor.supports(option):raise RuntimeError('Missing RGB control '+name)
            self.before[name]=self.sensor.get_option(option)
            r=self.sensor.get_option_range(option)
            self.ranges[name]=dict(min=r.min,max=r.max,step=r.step,default=r.default)
        atomic_json(self.out,dict(before=self.before,ranges=self.ranges,exposure_unit_us=100))
        try:
            self.sensor.set_option(rs.option.enable_auto_exposure,0)
            self.set('exposure',float(requested['exposure_us'])/100)
            self.set('gain',requested['gain'])
            self.cached=self.current()
        except Exception:
            self.restore();raise
    def set(self,name,value):
        r=self.ranges[name];step=r['step'] or 1
        value=r['min']+round((float(value)-r['min'])/step)*step
        if not r['min']<=value<=r['max']:raise ValueError('RGB control outside reported range')
        self.sensor.set_option(getattr(self.rs.option,name),value)
        actual=self.sensor.get_option(getattr(self.rs.option,name))
        if abs(actual-value)>step/2:raise RuntimeError('RGB control readback mismatch')
        if hasattr(self,'cached'):self.cached=self.current()
        return actual
    def current(self):
        result={n:float(self.sensor.get_option(getattr(self.rs.option,n))) for n in self.before}
        return dict(exposure_us=result['exposure']*100,gain=result['gain'],gain_unit='UVC',auto_exposure=result['enable_auto_exposure'])
    def restore(self):
        errors=[]
        # Restore manual values first and original auto/manual mode last.
        for name in ['exposure','gain','enable_auto_exposure']:
            try:self.sensor.set_option(getattr(self.rs.option,name),self.before[name])
            except Exception as e:errors.append(str(e))
        after={n:float(self.sensor.get_option(getattr(self.rs.option,n))) for n in self.before}
        if after['enable_auto_exposure']!=self.before['enable_auto_exposure']:errors.append('AE mode restoration failed')
        if not self.before['enable_auto_exposure'] and any(after[n]!=self.before[n] for n in ['exposure','gain']):errors.append('Manual restoration failed')
        atomic_json(self.out.with_name(self.out.stem+'-restored.json'),dict(before=self.before,after=after,errors=errors))
        if errors:raise RuntimeError('; '.join(errors))

