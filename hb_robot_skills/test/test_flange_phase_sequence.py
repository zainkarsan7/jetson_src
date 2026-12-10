"""Replay execution-phase races using the server's actual C++ branch bodies.

Only hardware calls and the re-entry diagnostic message construction are stubbed.
The back-cut/forward/tail and shutdown/retry decisions are extracted unchanged,
so this catches the SUCCESS-at-back-cut-boundary regression in executeCut itself.
No ROS nodes or hardware are started by this test.
"""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


def between(source, start, end):
    begin = source.index(start) + len(start)
    return source[begin:source.index(end, begin)]


def harness(source):
    reset = between(source, 'for(unsigned attempt=0;attempt<2;++attempt) {',
                    '    torch.setActiveSegment(cut.name);')
    phases = between(source, 'if(kerf_process_recording_) process_record.markDispatched();',
                     '            // Retain delayed joint samples')
    # Message construction has no execution decisions; retain its phase log.
    begin = phases.index('                    hb_robot_interfaces::msg::CutAxisTrajectory axis;')
    end = phases.index('                    RCLCPP_INFO(get_logger(),"[FLANGE ENTRY PHASE]', begin)
    phases = phases[:begin] + phases[end:]
    normal = between(source, '// Their source timestamps can still belong to the last cut segment.',
                     '        } while (false);')
    shutdown = between(source, '    // Recorder remains passive through shutdown; never join before output OFF.',
                       '    flange_tail_active_.store(false);')
    return PREAMBLE + '\n'.join((
        'int main(int argc,char** argv) {',
        'check(argc==2,"scenario required");scenario=argv[1];',
        'Cut cut;if(scenario=="no_tail")cut.flange_tail.reset();',
        'if(scenario=="no_back")cut.flange_backtrack.reset();',
        'if(scenario=="spent")cut.flange_retry_used=true;',
        'Torch torch;int goal_handle=0;std::string source_plan_id="saved";',
        'MotionOutcome outcome=MotionOutcome::FAILED;bool normal=false,idle=false;',
        'bool kerf_process_recording_=false;auto canceled=[] {return stopped;};',
        'for(unsigned attempt=0;attempt<2;++attempt) {', reset,
        phases, normal, shutdown, 'break;}',
        EXPECTATIONS, '}'))


PREAMBLE = r'''
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <vector>
using namespace std::chrono_literals;
using HeightClock=std::chrono::steady_clock;
enum class MotionOutcome {FAILED,SUCCESS};
enum class TorchCommandResult {CONFIRMED,FAILED};
std::string scenario;std::vector<std::string> events;
std::atomic<bool> flange_entry_interrupted_{false},flange_tail_active_{false};
bool stopped=false,fault=false;
void check(bool condition,const char* reason) {
 if(condition)return;
 std::cerr<<scenario<<": "<<reason<<"; events=";
 for(const auto& e:events)std::cerr<<e<<",";
 std::cerr<<"\n";std::exit(1);
}
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)
struct Cut {
 std::string name="top_flange";bool flange_retry_used=false;
 std::optional<int> flange_backtrack=1,flange_forward=2,flange_reentry_forward=3,flange_tail=4;
 struct {int cut=2;} process;
 struct {double flange_lead_out_m=.003;} parameters;
};
struct Torch {
 void armEntryArcLoss(bool) {}
 bool hasFault()const{return fault;}
 double transferLossGraceSeconds()const{return .001;}
 bool completeEntryBacktrack()const{return !flange_entry_interrupted_ && !fault;}
 void requestOutputOff(){events.push_back("off_request");}
 TorchCommandResult requestShutdown(std::chrono::milliseconds) {
  events.push_back("shutdown");return scenario=="off_failure" ? TorchCommandResult::FAILED : TorchCommandResult::CONFIRMED;
 }
 bool finishCut(){return !fault;}
};
bool disableHeightTracking(){events.push_back("tracking_off");return true;}
void stopHeightAsync(){events.push_back("height_stop");}
bool prepareFlangeReentry(Cut&,const std::string&,int,bool tail=false) {
 events.push_back(tail ? "tail_return" : "reentry_connection");
 return scenario!="connection_failure";
}
MotionOutcome executeMotion(int path,int,const std::string&) {
 const char* label=path==1?"back":path==2?"forward":path==3?"reentry_forward":"tail";
 events.push_back(label);
 if(path==1) {
  if(scenario=="healthy" || scenario=="forward_fault" || scenario=="tail_loss" || scenario=="tail_failure")
   return MotionOutcome::SUCCESS;
  if(scenario=="back_failure")return MotionOutcome::FAILED;
  if(scenario=="unrelated_fault"){fault=true;return MotionOutcome::FAILED;}
  // Reproduce loss arriving just as the controller returns its result.
  flange_entry_interrupted_=true;
  if(scenario=="canceled")stopped=true;
  return scenario=="back_loss_failed" ? MotionOutcome::FAILED : MotionOutcome::SUCCESS;
 }
 if(path==2 && scenario=="forward_fault"){fault=true;return MotionOutcome::FAILED;}
 if(path==3 && scenario=="second_loss"){fault=true;return MotionOutcome::FAILED;}
 if(path==4 && scenario=="tail_loss"){flange_entry_interrupted_=true;return MotionOutcome::SUCCESS;}
 if(path==4 && scenario=="tail_failure")return MotionOutcome::FAILED;
 return MotionOutcome::SUCCESS;
}
std::vector<std::string> motions() {
 std::vector<std::string> result;
 for(const auto& e:events)if(e=="back" || e=="forward" || e=="reentry_forward" || e=="tail" || e=="tail_return" || e=="reentry_connection")result.push_back(e);
 return result;
}
'''

EXPECTATIONS = r'''
std::vector<std::string> expected;
if(scenario=="back_loss_success" || scenario=="back_loss_failed") {
 expected={"back","reentry_connection","reentry_forward","tail","tail_return"};
 check(normal && outcome==MotionOutcome::SUCCESS,"retry must finish forward cut and tail");
 check(cut.flange_retry_used,"retry must be consumed");
} else if(scenario=="healthy" || scenario=="tail_loss") {
 expected={"back","forward","tail","tail_return"};
 check(normal,"healthy forward cut / terminal tail loss must return to endpoint");
 check(!cut.flange_retry_used,"tail must not consume entry retry");
} else if(scenario=="no_back") {
 expected={"forward","tail","tail_return"};check(normal,"forward-only cut must retain tail");
} else if(scenario=="no_tail") {
 expected={"back","reentry_connection","reentry_forward"};check(normal,"retry must also work with tail disabled");
} else if(scenario=="second_loss") {
 expected={"back","reentry_connection","reentry_forward"};check(!normal && cut.flange_retry_used,"second loss must not retry");
} else if(scenario=="forward_fault") {
 expected={"back","forward"};check(!normal,"forward fault must not enter tail");
} else if(scenario=="tail_failure") {
 expected={"back","forward","tail"};check(!normal,"unrelated tail failure must require recovery");
} else if(scenario=="connection_failure") {
 expected={"back","reentry_connection"};check(!normal && cut.flange_retry_used,"failed connection consumes retry without dispatch");
} else {
 expected={"back"};check(!normal,"unhandled / denied retry must not complete cut");
}
check(motions()==expected,"unexpected phase sequence");
std::cout<<scenario<<": PASS\n";
'''


class FlangePhaseSequenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = Path(os.environ.get('FLANGE_PHASE_SOURCE',
            str(Path(__file__).resolve().parents[1] / 'src/cut_profile_server.cpp')))
        cls.temp = tempfile.TemporaryDirectory(prefix='flange-phase-test-')
        cls.addClassCleanup(cls.temp.cleanup)
        cpp = Path(cls.temp.name) / 'phase_test.cpp'
        cpp.write_text(harness(source.read_text()))
        cls.binary = Path(cls.temp.name) / 'phase_test'
        subprocess.run(['c++', '-std=c++17', '-pthread', '-Wall', '-Wextra',
                        str(cpp), '-o', str(cls.binary)], check=True, capture_output=True, text=True)

    def test_phase_sequences(self):
        for scenario in ('back_loss_success', 'back_loss_failed', 'healthy', 'no_tail',
                         'no_back', 'second_loss', 'forward_fault', 'tail_loss',
                         'tail_failure', 'spent', 'canceled', 'unrelated_fault',
                         'off_failure', 'connection_failure', 'back_failure'):
            with self.subTest(scenario=scenario):
                result = subprocess.run([str(self.binary), scenario], capture_output=True,
                                        text=True, timeout=5)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                print(result.stdout.strip())


if __name__ == '__main__':
    unittest.main()
