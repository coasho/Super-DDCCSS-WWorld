"""Physical mass, contact and propulsion shells. Aerodynamics use the shared aircraft VLM writer."""
import json
import math
import os
LB, FT, IN = (0.45359237, 0.3048, 0.0254)
SLUGFT2 = 1.35581795
RING = 6

def _card(path):
    with open(path, encoding='utf-8') as f:
        return json.load(f)

def _value(card, name, fallback=None):
    p = card.get('parameters', {}).get(name)
    return p['value'] if p else fallback

def model_name(card):
    """The flight model's name: its card's model without "jsbsim:" (None: it has none)."""
    m = card.get('model', '')
    return m[7:] if m.startswith('jsbsim:') else None

def store_xml(card):
    """The tank/pod mass, contact and distributed fuel shell; aerodynamic XML is shared."""
    if card.get('class') not in ('tank','pod') or not model_name(card):return None
    m=_value(card,'mass_kg')
    length,diameter=_value(card,'length_m'),_value(card,'diameter_m')
    if not (m and length and diameter):return None
    from . import stores
    r=.5*diameter;frontal=math.pi*r*r;cg=.5*length;cp=cg;k=1/IN
    ixx,iyy,izz=stores.body_inertia(stores.tank_spec(card),m,solid=False)
    full=m+(_value(card,'fuel_kg',0.) or 0.)
    spring,damping=20.*full/LB,2.*full/LB
    def loc(name,x):
        return '<location name="%s" unit="IN"><x>%.17g</x><y>0</y><z>0</z></location>'%(name,x*k)
    def contacts(name,x):
        rows=[]
        for i in range(RING):
            a=2.*math.pi*(i+.5)/RING
            rows.append('<contact type="STRUCTURE" name="%s %d"><location unit="IN"><x>%.17g</x><y>%.17g</y><z>%.17g</z></location><static_friction>0.8</static_friction><dynamic_friction>0.5</dynamic_friction><spring_coeff unit="LBS/FT">%.17g</spring_coeff><damping_coeff unit="LBS/FT/SEC">%.17g</damping_coeff></contact>'%(name,i+1,x*k,r*math.cos(a)*k,r*math.sin(a)*k,spring/RING,damping/RING))
        return '\n'.join(rows)
    return _template(card,locals())


def _template(card, v):
    frontal, diameter, length, cp, cg, ixx, iyy, izz, m, r, k = (v[n] for n in ('frontal', 'diameter', 'length', 'cp', 'cg', 'ixx', 'iyy', 'izz', 'm', 'r', 'k'))
    loc,contacts=v['loc'],v['contacts']
    if card.get('class') == 'tank':
        # B-49: distribute external-tank fuel across 3 axial bays (fwd 28%, mid 50%, aft 72% of length)
        bays = (
            ('fuel_fwd', 0.28 * length, 0.88 * r, 0.24 * length),
            ('fuel_mid', 0.50 * length, 0.95 * r, 0.28 * length),
            ('fuel_aft', 0.72 * length, 0.84 * r, 0.24 * length),
        )
        pointmasses = '\n'.join(
            '        <pointmass name="%s">\n'
            '            <form shape="cylinder">\n'
            '                <radius unit="IN"> %.3f </radius>\n'
            '                <length unit="IN"> %.3f </length>\n'
            '            </form>\n'
            '            <weight unit="LBS"> 0 </weight>\n'
            '            <location unit="IN"> <x> %.3f </x> <y> 0 </y> <z> 0 </z> </location>\n'
            '        </pointmass>' % (nm, rad * k, blen * k, bx * k)
            for nm, bx, rad, blen in bays
        )
        fcs_block = '    <flight_control name="none">\n        <property value="3"> fsim/store/fuel-compartments </property>\n    </flight_control>'
    else:
        pointmasses = ''
        fcs_block = '    <flight_control name="none">\n        <property value="0"> fsim/store/fuel-compartments </property>\n    </flight_control>'
    pm_block = ('\n' + pointmasses) if pointmasses else ''
    return '<?xml version="1.0"?>\n<!-- Written by hangar (tools/hangar/hangar/storemodels.py) from the store card %s: the store flying on its own once it\n     is released or jettisoned (MS-7g). Its aerodynamics use the shared aircraft VLM tables and writer. Do not edit. -->\n<fdm_config name="%s" version="2.0" release="ALPHA">\n    <fileheader>\n        <author> hangar </author>\n        <description> %s, released </description>\n    </fileheader>\n    <metrics>\n        <wingarea unit="FT2"> %.4f </wingarea>\n        <wingspan unit="FT"> %.4f </wingspan>\n        <chord unit="FT"> %.4f </chord>\n        <htailarea unit="FT2"> 0 </htailarea>\n        <htailarm unit="FT"> 0 </htailarm>\n        <vtailarea unit="FT2"> 0 </vtailarea>\n        <vtailarm unit="FT"> 0 </vtailarm>\n%s\n%s\n%s\n    </metrics>\n    <mass_balance negated_crossproduct_inertia="false">\n        <ixx unit="SLUG*FT2"> %.4f </ixx>\n        <iyy unit="SLUG*FT2"> %.4f </iyy>\n        <izz unit="SLUG*FT2"> %.4f </izz>\n        <emptywt unit="LBS"> %.17g </emptywt>\n%s%s\n    </mass_balance>\n    <ground_reactions>\n%s\n%s\n    </ground_reactions>\n    <propulsion/>\n%s\n\n</fdm_config>\n' % (card['id'], model_name(card), card.get('designation', card['id']), frontal / FT ** 2, diameter / FT, length / FT, loc('AERORP', cp), loc('EYEPOINT', cg), loc('VRP', cg), ixx / SLUGFT2, iyy / SLUGFT2, izz / SLUGFT2, m / LB, loc('CG', cg), pm_block, contacts('nose', 0.1 * length), contacts('tail', 0.9 * length), fcs_block)
def cargo_xml(card):
    """The JSBSim definition of a cargo store on its own (None: not one, or its card lacks its size): a uniform box
    with tare emptywt + configurable cargo_load pointmass and staged drogue/main parachute properties (B-34)."""
    if card.get('class') != 'cargo' or not model_name(card):
        return None
    m = _value(card, 'mass_kg')
    L, W, H = (_value(card, 'length_m'), _value(card, 'width_m'), _value(card, 'height_m'))
    if not (m and L and W and H):
        return None
    tare = _value(card, 'empty_mass_kg', m)
    if tare is None or tare <= 0.0 or tare > m:
        tare = m
    load = max(0.0, m - tare)
    k = 1.0 / IN
    ixx, iyy, izz = (m * (W * W + H * H) / 12.0, m * (L * L + H * H) / 12.0, m * (L * L + W * W) / 12.0)
    cg = 0.5 * L
    front, side, top = (W * H, L * H, L * W)
    spring, damping = (20.0 * m / LB, 2.0 * m / LB)

    def loc(name):
        return '        <location name="%s" unit="IN"> <x> %.3f </x> <y> 0 </y> <z> 0 </z> </location>' % (name, cg * k)
    corners = []
    for i, x in enumerate((0.0, L)):
        for j, y in enumerate((-0.5 * W, 0.5 * W)):
            for n, z in enumerate((-0.5 * H, 0.5 * H)):
                corners.append('        <contact type="STRUCTURE" name="corner %d">\n            <location unit="IN"> <x> %.3f </x> <y> %.3f </y> <z> %.3f </z> </location>\n            <static_friction> 0.8 </static_friction>\n            <dynamic_friction> 0.6 </dynamic_friction>\n            <spring_coeff unit="LBS/FT"> %.0f </spring_coeff>\n            <damping_coeff unit="LBS/FT/SEC"> %.0f </damping_coeff>\n        </contact>' % (4 * i + 2 * j + n + 1, x * k, y * k, z * k, spring / 4.0, damping / 4.0))
    load_pm = ('        <pointmass name="cargo_load">\n'
               '            <weight unit="LBS"> %.17g </weight>\n'
               '            <location unit="IN"> <x> %.3f </x> <y> 0 </y> <z> 0 </z> </location>\n'
               '        </pointmass>' % (load / LB, cg * k))
    fcs_block = ('    <flight_control name="cargo">\n'
                 '        <property value="0"> fsim/store/fuel-compartments </property>\n'
                 '        <property value="%.17g"> fsim/store/cargo-tare-kg </property>\n'
                 '    </flight_control>' % tare)
    return '<?xml version="1.0"?>\n<!-- Written by hangar (tools/hangar/hangar/storemodels.py) from the store card %s: the cargo on its own once it has\n     left its aircraft\'s hold. Its aerodynamics use the shared aircraft VLM tables and writer. Do not edit. -->\n<fdm_config name="%s" version="2.0" release="ALPHA">\n    <fileheader>\n        <author> hangar </author>\n        <description> %s, released </description>\n    </fileheader>\n    <metrics>\n        <wingarea unit="FT2"> %.4f </wingarea>\n        <wingspan unit="FT"> %.4f </wingspan>\n        <chord unit="FT"> %.4f </chord>\n        <htailarea unit="FT2"> 0 </htailarea>\n        <htailarm unit="FT"> 0 </htailarm>\n        <vtailarea unit="FT2"> 0 </vtailarea>\n        <vtailarm unit="FT"> 0 </vtailarm>\n%s\n%s\n%s\n    </metrics>\n    <mass_balance negated_crossproduct_inertia="false">\n        <ixx unit="SLUG*FT2"> %.4f </ixx>\n        <iyy unit="SLUG*FT2"> %.4f </iyy>\n        <izz unit="SLUG*FT2"> %.4f </izz>\n        <emptywt unit="LBS"> %.17g </emptywt>\n%s\n%s\n    </mass_balance>\n    <ground_reactions>\n%s\n    </ground_reactions>\n    <propulsion/>\n%s\n\n</fdm_config>\n' % (card['id'], model_name(card), card.get('designation', card['id']), front / FT ** 2, W / FT, L / FT, loc('AERORP'), loc('EYEPOINT'), loc('VRP'), ixx / SLUGFT2, iyy / SLUGFT2, izz / SLUGFT2, tare / LB, loc('CG'), load_pm, '\n'.join(corners), fcs_block)


def _install_cargo_parachute(xml_text, card):
    """Attach staged extraction-drogue and main-canopy parachute drag + riser damping to released cargo XML (B-34)."""
    drogue_cds = _value(card, 'drogue_cds_m2', 0.0) or 0.0
    main_cds = _value(card, 'main_cds_m2', 0.0) or 0.0
    if not (drogue_cds > 0.0 or main_cds > 0.0):
        return xml_text
    import xml.etree.ElementTree as ET
    t_drogue = float(_value(card, 'drogue_deploy_s', 1.0))
    t_main = float(_value(card, 'main_deploy_s', 3.0))
    t_inflate = float(_value(card, 'main_inflate_s', 4.0))
    L_ft = float(_value(card, 'length_m', 2.0)) / FT
    drogue_sqft = float(drogue_cds) / (FT * FT)
    main_sqft = float(main_cds) / (FT * FT)
    root = ET.fromstring(xml_text)
    fcs = root.find('flight_control')
    if fcs is None:
        fcs = ET.SubElement(root, 'flight_control', name='cargo')
    ch = ET.fromstring(
        '<channel name="Cargo Parachute (B-34)">'
        '  <fcs_function name="fsim/parachute/drogue-norm"><function><table>'
        '    <independentVar lookup="row">simulation/sim-time-sec</independentVar>'
        '    <tableData>\n      0.0 0.0\n      %.4f 0.0\n      %.4f 1.0\n    </tableData>'
        '  </table></function></fcs_function>'
        '  <fcs_function name="fsim/parachute/main-norm"><function><table>'
        '    <independentVar lookup="row">simulation/sim-time-sec</independentVar>'
        '    <tableData>\n      0.0 0.0\n      %.4f 0.0\n      %.4f 1.0\n    </tableData>'
        '  </table></function></fcs_function>'
        '  <fcs_function name="fsim/parachute/airborne-norm"><function><table>'
        '    <independentVar lookup="row">position/h-agl-ft</independentVar>'
        '    <tableData>\n      0.0 0.0\n      4.0 0.0\n      10.0 1.0\n    </tableData>'
        '  </table></function></fcs_function>'
        '  <fcs_function name="fsim/parachute/cds-sqft"><function><product>'
        '    <property>fsim/parachute/airborne-norm</property>'
        '    <sum>'
        '      <product><property>fsim/parachute/drogue-norm</property><value>%.6f</value></product>'
        '      <product><property>fsim/parachute/main-norm</property><value>%.6f</value></product>'
        '    </sum>'
        '  </product></function></fcs_function>'
        '</channel>' % (t_drogue, t_drogue + 0.5, t_main, t_main + t_inflate, drogue_sqft, main_sqft)
    )
    fcs.append(ch)
    aero = root.find('aerodynamics')
    if aero is not None:
        drag_axis = aero.find("axis[@name='DRAG']")
        if drag_axis is None:
            drag_axis = ET.SubElement(aero, 'axis', name='DRAG')
        drag_axis.append(ET.fromstring(
            '<function name="aero/force/Drag_parachute">'
            '  <description>Staged drogue and main canopy parachute drag (B-34)</description>'
            '  <product>'
            '    <property>aero/qbar-psf</property>'
            '    <property>fsim/parachute/cds-sqft</property>'
            '  </product>'
            '</function>'
        ))
        # Pendulum riser rotational damping proportional to active canopy drag area
        for axis_name, rate_prop, fn_name in (
            ('ROLL', 'velocities/p-rad_sec', 'aero/moment/Roll_parachute_damping'),
            ('PITCH', 'velocities/q-rad_sec', 'aero/moment/Pitch_parachute_damping'),
            ('YAW', 'velocities/r-rad_sec', 'aero/moment/Yaw_parachute_damping'),
        ):
            ax = aero.find("axis[@name='%s']" % axis_name)
            if ax is None:
                ax = ET.SubElement(aero, 'axis', name=axis_name)
            ax.append(ET.fromstring(
                '<function name="%s">'
                '  <description>Parachute riser rotational damping (B-34)</description>'
                '  <quotient>'
                '    <product>'
                '      <value>%.6f</value>'
                '      <property>aero/qbar-psf</property>'
                '      <property>fsim/parachute/cds-sqft</property>'
                '      <property>%s</property>'
                '    </product>'
                '    <max><property>velocities/vt-fps</property><value>15.0</value></max>'
                '  </quotient>'
                '</function>' % (fn_name, -0.15 * L_ft * L_ft, rate_prop)
            ))
    ET.indent(root, space='    ')
    return ET.tostring(root, encoding='unicode')

def files(card):
    """The store's flight model as its files, {path under aircraft/stores/<model>/: text}: a tank's, a pod's and a cargo
    store's definition from its card; a missile's and a bomb's from its design, a missile's with its motor's and its
    nozzle's (storebodies.py). None: its card lacks what it is written from."""
    text = store_xml(card) or cargo_xml(card)
    if text is not None:
        from . import components
        selected = components.resolve(card, 'aerodynamics')
        if selected is not None:
            components._available(selected, components.AERODYNAMICS, (), ('model', 'design', 'source'), card)
            if selected['bindings']['source'] != 'vlm':
                raise ValueError('components: native store aerodynamic source mismatch')
        from . import pipeline, airframe
        from pathlib import Path
        path = Path(pipeline.repo_root()) / 'aircraft' / model_name(card) / (model_name(card) + '.toml')
        text = airframe.install(text, path, card=card)
        if card.get('class') == 'cargo':
            text = _install_cargo_parachute(text, card)
        return {model_name(card) + '.xml': text}
    from . import storebodies
    return storebodies.files(card)

def write(cards_dir, aircraft_dir):
    """Compatibility entrypoint; publication always uses the normal build stage."""
    from pathlib import Path
    from . import pipeline,storestages
    root=Path(pipeline.repo_root())
    if Path(cards_dir).resolve()!=(root/'assets/stores').resolve() or Path(aircraft_dir).resolve()!=(root/'aircraft/stores').resolve():
        raise ValueError('Store publication uses project-owned normal build paths')
    written=[]
    for name,source in storestages.designs().items():
        d=pipeline.Design(source)
        stage=storestages.build(d)
        written.append(stage['path'])
    return written


def main():
    from . import pipeline
    root = pipeline.repo_root()
    for p in write(os.path.join(root, 'assets', 'stores'), os.path.join(root, 'aircraft', 'stores')):
        print(p)
if __name__ == '__main__':
    main()
