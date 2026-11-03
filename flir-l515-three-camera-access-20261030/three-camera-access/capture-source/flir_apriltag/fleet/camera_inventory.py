"""Validate saved camera inventory without SDK, network or ownership changes."""


class CameraInventoryError(RuntimeError):
    pass


def validate_inventory(rows,expected):
    issues=[];by_serial={}
    if not isinstance(rows,list):raise CameraInventoryError('Camera inventory is not a list')
    for row in rows:
        if not isinstance(row,dict):issues.append('Malformed camera inventory entry');continue
        serial=row.get('serial_expected')
        if not isinstance(serial,str):issues.append('Malformed inventory serial: '+repr(serial));continue
        if serial in by_serial:issues.append('Duplicate inventory entry: '+str(serial))
        by_serial[serial]=row
    wanted={x['serial'] for x in expected}
    for serial in set(by_serial)-wanted:issues.append('Unexpected inventory serial: '+str(serial))
    for item in expected:
        serial=item['serial'];row=by_serial.get(serial)
        if row is None:issues.append('Missing inventory serial: '+serial);continue
        prefix=serial+' at '+item['ip']+': '
        bootstrap=row.get('bootstrap') or {}
        if not isinstance(bootstrap,dict):bootstrap={}
        for label,value,want in [('IP',row.get('ip'),item['ip']),('serial',bootstrap.get('serial'),serial),('firmware',bootstrap.get('firmware'),item['firmware'])]:
            if value!=want:issues.append(prefix+label+'='+repr(value)+' expected '+repr(want))
        privilege=bootstrap.get('control_privilege')
        if type(privilege) is not int or privilege!=0:
            issues.append(prefix+'control_privilege='+repr(privilege)+' expected0 (free); refusing takeover')
        if row.get('state')!='read_complete':
            issues.append(prefix+'state='+repr(row.get('state'))+'; '+str(row.get('error','No completed inventory read'))[:256])
    if issues:raise CameraInventoryError('Camera inventory validation failed: '+'; '.join(issues))
    return [by_serial[x['serial']] for x in expected]
