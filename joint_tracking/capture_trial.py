"""Build a finite-time endpoint-capture experiment; no SDK or robot access."""
from pathlib import Path
import shutil,subprocess


def build_trial():
    d=Path('build/endpoint-capture');d.mkdir(exist_ok=True)
    for name in ('timed_core.hpp','timed_types.hpp','endpoint_capture.hpp','fixed_a.hpp'):
        shutil.copy2(Path('joint_tracking')/name,d/name)
    source=Path('joint_tracking/tail_replay.cpp').read_text().replace('if(argc!=4)return 2;', 'if(argc!=8)return 2;')
    source=source.replace('fixed_a::apply_motion_limits(l);','fixed_a::apply_motion_limits(l);for(unsigned j=0;j<axes;++j){l.amax[j]=std::stod(argv[4])*fixed_a::rad;l.amin[j]=-l.amax[j];l.jerk[j]=std::stod(argv[5])*fixed_a::rad;}')
    source=source.replace('e.delay=std::stod(argv[2]);','e.delay=std::stod(argv[2]);e.capture_enabled=true;e.capture_tolerance=std::stod(argv[6])*fixed_a::rad;e.capture_always=std::stoi(argv[7]);')
    source=source.replace('if(e.reason!=None||e.state==Fault)return 5;','if(e.reason!=None||e.state==Fault){std::cerr<<"plan failure at "<<t<<" points "<<sent<<" reason "<<e.reason<<"\\n";return 5;}')
    source=source.replace(' return sent==n?0:7;',' std::cerr<<"capture_plans="<<e.capture_plans<<" quintics="<<e.capture_quintics<<"\\n";return sent==n?0:7;')
    (d/'replay.cpp').write_text(source)
    subprocess.run(['c++','-O2','-std=c++17','-I',str(d),str(d/'replay.cpp'),'-o',str(d/'replay')],check=True)
    return d


if __name__=='__main__':build_trial()
