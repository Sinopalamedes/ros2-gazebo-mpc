"""Export a single validated telemetry stream for PlotJuggler CSV review."""
import argparse
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from vehicle_execution.observability.carla_telemetry import TelemetryState

GROUPS=[('Lateral error (m)',('cross_track_error_m',)),
        ('Speed (m/s)',('speed_mps','target_speed_mps')),
        ('Heading error (rad)',('heading_error_rad',)),
        ('Steering (rad)',('steer_command_rad','measured_front_wheel_mean_rad')),
        ('Acceleration (m/s2)',('acceleration_command_mps2','acceleration_measured_mps2')),
        ('Actuators (0..1)',('throttle','brake'))]

def export(stream,output):
    state=TelemetryState();rows=[]
    for line in stream.read_text().splitlines():
        event=json.loads(line)
        kind=state.accept(event)
        if kind=='reference' and rows:raise ValueError('ONE_RUN_PER_EXPORT')
        if kind=='sample':rows.append(event['diagnostics'])
    if not rows:raise ValueError('NO_SAMPLES')
    output.mkdir(parents=True,exist_ok=True)
    csv_path=output/'diagnostics.csv'
    names=['sim_time_s']+sorted(set().union(*(row.keys() for row in rows))-{'sim_time_s'})
    with csv_path.open('w',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=names)
        writer.writeheader();writer.writerows(rows)
    for live in (False,True):
        root=ET.Element('root')
        tabs=ET.SubElement(root,'tabbed_widget',name='Main Window',parent='main_window')
        tab=ET.SubElement(tabs,'Tab',tab_name='Controller diagnostics',containers='1')
        container=ET.SubElement(tab,'Container')
        vertical=ET.SubElement(container,'DockSplitter',orientation='-',count='3',sizes='.333;.333;.334')
        for index in range(3):
            horizontal=ET.SubElement(vertical,'DockSplitter',orientation='|',count='2',sizes='.5;.5')
            for title,signals in GROUPS[2*index:2*index+2]:
                area=ET.SubElement(horizontal,'DockArea',name=title)
                plot=ET.SubElement(area,'plot',mode='TimeSeries',style='Lines',line_width='1.5')
                ET.SubElement(plot,'range',left='0',right=str(rows[-1]['sim_time_s']),bottom='2',top='-2')
                for signal,color in zip(signals,('#2480ef','#e06020')):
                    curve='/p1/diagnostics/'+signal+'/data' if live else signal
                    ET.SubElement(plot,'curve',name=curve,color=color)
        ET.SubElement(tabs,'currentTabIndex',index='0')
        ET.SubElement(root,'use_relative_time_offset',enabled='false')
        ET.SubElement(root,'streaming_buffer_size',value='300')
        if live:
            plugins=ET.SubElement(root,'Plugins')
            plugin=ET.SubElement(plugins,'plugin',ID='ROS2 Topic Subscriber')
            for name,value in [('use_header_stamp','false'),('discard_large_arrays','true'),
                               ('max_array_size','100'),('boolean_strings_to_number','true'),
                               ('remove_suffix_from_strings','true')]:
                ET.SubElement(plugin,name,value=value)
            topics=['/p1/diagnostics/'+name for name in names if name!='sim_time_s']
            topics+=['/p1/diagnostics/sim_time_s','/p1/diagnostics/live']
            ET.SubElement(plugin,'selected_topics',value=';'.join(topics))
        if not live:
            files=ET.SubElement(root,'previouslyLoaded_Datafiles')
            info=ET.SubElement(files,'fileInfo',filename='diagnostics.csv',prefix='')
            plugin=ET.SubElement(info,'plugin',ID='DataLoad CSV')
            ET.SubElement(plugin,'parameters',time_axis='sim_time_s',delimiter='0',skip_rows='0')
        ET.indent(root)
        ET.ElementTree(root).write(output/('plotjuggler-live.xml' if live else 'plotjuggler-review.xml'),encoding='utf-8',xml_declaration=True)
    return dict(samples=len(rows),run_id=state.reference['run_id'],terminal=state.terminal,
                time_axis='CARLA elapsed simulation seconds',csv=str(csv_path))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stream',type=Path);parser.add_argument('output',type=Path)
    args=parser.parse_args()
    print(json.dumps(export(args.stream,args.output)))
