import os, shutil, xml.etree.ElementTree as ET
H = os.path.expanduser("~")
for p in [H+"/ardupilot_gazebo/models/nidar_arena/model.sdf", H+"/NIDAR2027/gazebo/models/nidar_arena/model.sdf"]:
    print("==", p)
    if not os.path.isfile(p): print("   not found"); continue
    t = ET.parse(p); r = t.getroot(); m = r if r.tag == "model" else r.find("model")
    print("   static before:", m.findtext("static"))
    for l in m.findall("link"):
        print("   link", l.get("name"), "visual:", len(l.findall("visual")), "collision:", len(l.findall("collision")))
    s = m.find("static")
    if s is None: s = ET.Element("static"); m.insert(0, s)
    s.text = "true"
    if not any(l.get("name") == "ground_collision" for l in m.findall("link")):
        m.append(ET.fromstring('<link name="ground_collision"><collision name="ground"><geometry><plane><normal>0 0 1</normal><size>1000 1000</size></plane></geometry></collision></link>'))
    shutil.copy2(p, p + ".old"); t.write(p, encoding="unicode", xml_declaration=True)
    m2 = ET.parse(p).getroot(); m2 = m2 if m2.tag == "model" else m2.find("model")
    ok = m2.findtext("static") == "true" and m2.find("link[@name='ground_collision']/collision/geometry/plane") is not None
    print("   CHECK:", "OK" if ok else "FAILED")
