"""Stage 1 orchestration and executor regression checks without model calls."""
from __future__ import annotations
from contextlib import chdir
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from codesign.target_annotation.models import RunConfig,ProgramCandidate,ExecutionReport
from codesign.target_annotation.loop import run_annotation
from codesign.target_annotation.execution.worker import validate
from codesign.target_annotation.primitives.motion import pose,interpolate,angle
from codesign.target_annotation.primitives.controller import PrimitiveController
from codesign.target_annotation.recording.artifacts import save
from codesign.target_annotation import runner


class FakeCode:
    def generate(self,*args):
        return ProgramCandidate('def main(api):\n    api.wait(0.1)\n')


class FakeCritic:
    def __init__(self):
        self.calls=0

    def diagnose(self,*args):
        self.calls+=1
        return {'edits':['repair']}


class FakeExecutor:
    def __init__(self,statuses):
        self.statuses=iter(statuses)
        self.calls=0
        self.critic_frames=()

    def execute(self,candidate,attempt,directory):
        self.calls+=1
        report=ExecutionReport(next(self.statuses),'test',attempt)
        save(directory/'constraints.json',{'primitives':[]})
        save(directory/'report.json',report)
        return report


class AnnotationRunnerLoggingTests(unittest.TestCase):
    def setUp(self):
        directory=self.enterContext(tempfile.TemporaryDirectory())
        self.root=Path(directory)
        self.repository=self.root/'repository'
        self.enterContext(patch.object(runner,'__file__',str(self.repository/'codesign'/'target_annotation'/'runner.py')))
        self.program=self.root/'input.py'
        self.program.write_text('def main(api):\n    api.wait(0.1)\n')
        self.environment=Mock()
        self.make_environment=self.enterContext(patch(
            'codesign.target_annotation.simulation.environment.make_environment',return_value=self.environment))
        self.enterContext(patch('codesign.target_annotation.context.prepare_context',return_value=({},())))
        self.executor=Mock()
        self.executor.execute.side_effect=self.execute
        self.enterContext(patch('codesign.target_annotation.execution.executor.Executor',return_value=self.executor))
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        self.enterContext(patch.dict(TASK_REGISTRY,{runner.SUITE:[
            SimpleNamespace(TASK_ID=task) for task in ('first','second','third')]}))
        self.enterContext(patch('builtins.print'))

    def execute(self,candidate,attempt,directory):
        report=ExecutionReport('accepted','test',attempt,success=True)
        save(directory/'constraints.json',{'primitives':[]})
        save(directory/'report.json',report)
        return report

    def run_cli(self,*arguments):
        with patch('sys.argv',['annotation','--program',str(self.program),*arguments]):
            return runner.main()

    def read_json(self,path):
        return json.loads(path.read_text())

    def test_default_runs_are_unique_and_rooted_in_repository(self):
        with chdir(self.root):
            self.assertEqual(self.run_cli('--task','first'),0)
            self.assertEqual(self.run_cli('--task','first'),0)
        runs=list((self.repository/'.log'/'target_annotations'/'workstation_assistant').iterdir())
        self.assertEqual(len(runs),2)
        for output in runs:
            self.assertRegex(output.name,r'^\d{8}T\d{6}\.\d{6}Z-[0-9a-f-]{36}$')
            self.assertEqual(self.read_json(output/'config.json')['output'],str(output))
            self.assertEqual(self.read_json(output/'result.json')['status'],'success')
            self.assertEqual(self.read_json(output/'suite_result.json')['first']['status'],'success')
            self.assertTrue((output/'accepted'/'manifest.json').is_file())

    def test_pantry_suite_selection(self):
        from byorobotsim.envs.task.registry import TASK_REGISTRY
        with patch.dict(TASK_REGISTRY,{'pantry_assistant':[SimpleNamespace(TASK_ID='pantry_task')]}):
            self.assertEqual(self.run_cli('--suite','pantry_assistant','--task','pantry_task'),0)
        self.assertEqual(self.make_environment.call_args.args[0],'pantry_task')
        self.assertTrue((self.repository/'.log'/'target_annotations'/'pantry_assistant').is_dir())

    def test_explicit_output_keeps_single_task_layout(self):
        with chdir(self.root):
            self.assertEqual(self.run_cli('--task','first','--output','custom'),0)
        output=self.root/'custom'
        self.assertTrue((output/'attempts'/'001'/'report.json').is_file())
        self.assertEqual(self.read_json(output/'result.json')['status'],'success')
        self.assertFalse((self.repository/'.log').exists())

    def test_reference_annotation_is_labeled_separately_from_current_task(self):
        source=self.root/'reference'; (source/'accepted').mkdir(parents=True)
        save(source/'context.json',dict(task='other_task',layout='layout01',style='style01',seed=0))
        save(source/'accepted'/'manifest.json',dict(attempt=1))
        (source/'accepted'/'program.py').write_text('def main(api):\n    api.wait(.2)\n')
        output=self.root/'with_reference'
        self.assertEqual(self.run_cli('--task','first','--reference-run',str(source),
                                     '--output',str(output)),0)
        reference=self.read_json(output/'context.json')['reference_annotations'][0]
        self.assertEqual(reference['task'],'other_task')
        self.assertIn('api.wait(.2)',reference['program_source'])
        self.assertEqual(self.make_environment.call_args.args[0],'first')

    def test_motion_speed_options_reach_executor(self):
        self.run_cli('--task','first','--output',str(self.root/'speeds'),
                     '--linear-speed','0.12','--angular-speed','0.8')
        config=self.read_json(self.root/'speeds'/'config.json')
        self.assertEqual(config['linear_speed_m_s'],.12)
        self.assertEqual(config['angular_speed_rad_s'],.8)

    def test_model_logs_omit_image_payloads_and_previews(self):
        output=self.root/'model_run'
        event=dict(event='model_request',previews=['pixels'],images=[{'camera_id':'camera_1'}],
                   input=[dict(role='user',content=[dict(type='input_text',text='diagnose'),
                   dict(type='input_image',image_url='data:image/png;base64,secret-pixels')])])

        def run(config,context,code,critic,executor):
            """Invoke the runner's real observer with an image-bearing model event."""
            code.client.observer(event)
            return dict(status='failed')

        def client(*args,**kwargs):
            """Keep the real runner's observer but avoid network clients."""
            return SimpleNamespace(observer=kwargs['observer'],close=lambda:None)

        with patch('sys.argv',['annotation','--task','first','--output',str(output),'--model','test']), \
             patch('utils.agents.client.OpenAIAgentClient',side_effect=client), \
             patch('codesign.target_annotation.loop.run_annotation',side_effect=run):
            self.assertEqual(runner.main(),1)
        logged=(output/'model_events.jsonl').read_text()
        self.assertNotIn('secret-pixels',logged)
        self.assertNotIn('previews',json.loads(logged))
        self.assertIn('omitted_from_log',logged)
        self.assertEqual(event['input'][0]['content'][1]['image_url'],'data:image/png;base64,secret-pixels')

    def test_default_suite_groups_tasks_beneath_one_run(self):
        self.assertEqual(self.run_cli(),0)
        runs=list((self.repository/'.log'/'target_annotations'/'workstation_assistant').iterdir())
        self.assertEqual(len(runs),1)
        summary=self.read_json(runs[0]/'suite_result.json')
        self.assertEqual(set(summary),{'first','second','third'})
        for task in summary:
            self.assertEqual(summary[task]['status'],'success')
            self.assertEqual(self.read_json(runs[0]/task/'result.json')['status'],'success')

    def test_subset_runs_only_selected_tasks_in_requested_order(self):
        output=self.root/'subset'
        self.assertEqual(self.run_cli('--task','third','first','--output',str(output)),0)
        self.assertEqual([call.args[0] for call in self.make_environment.call_args_list],['third','first'])
        self.assertEqual(set(self.read_json(output/'suite_result.json')),{'third','first'})
        for task in ('third','first'):
            self.assertTrue((output/task/'accepted'/'manifest.json').is_file())
        self.assertFalse((output/'second').exists())

    def test_repeated_task_options_and_alias_deduplicate(self):
        output=self.root/'subset'
        self.assertEqual(self.run_cli('--tasks','third','--task','first','third','--output',str(output)),0)
        self.assertEqual([call.args[0] for call in self.make_environment.call_args_list],['third','first'])

    def test_invalid_task_selection_is_rejected_before_writing(self):
        for tasks in (['missing'],['all','first']):
            with self.subTest(tasks=tasks),patch('sys.stderr'),self.assertRaises(SystemExit) as raised:
                self.run_cli('--task',*tasks,'--output',str(self.root/'invalid'))
            self.assertEqual(raised.exception.code,2)
            self.assertFalse((self.root/'invalid').exists())
        self.make_environment.assert_not_called()

    def test_subset_existing_task_is_rejected_before_any_execution(self):
        output=self.root/'subset'
        (output/'first').mkdir(parents=True)
        with patch('sys.stderr'),self.assertRaises(SystemExit) as raised:
            self.run_cli('--task','third','first','--output',str(output))
        self.assertEqual(raised.exception.code,2)
        self.assertFalse((output/'third').exists())
        self.assertFalse((output/'suite_result.json').exists())
        self.make_environment.assert_not_called()

    def test_existing_output_is_rejected_without_overwriting(self):
        output=self.root/'custom'
        self.run_cli('--task','first','--output',str(output))
        summary=(output/'suite_result.json').read_bytes()
        with patch('sys.stderr'), self.assertRaises(SystemExit) as raised:
            self.run_cli('--task','first','--output',str(output))
        self.assertEqual(raised.exception.code,2)
        self.assertEqual((output/'suite_result.json').read_bytes(),summary)
        self.assertEqual(self.executor.execute.call_count,1)

    def test_suite_summary_survives_interruption_with_pending_tasks(self):
        output=self.root/'suite'

        def execute(candidate,attempt,directory):
            if directory.parents[1].name=='second':
                summary=self.read_json(output/'suite_result.json')
                self.assertEqual({task:r['status'] for task,r in summary.items()},
                                 dict(first='success',second='running',third='pending'))
                raise KeyboardInterrupt
            return self.execute(candidate,attempt,directory)

        self.executor.execute.side_effect=execute
        with self.assertRaises(KeyboardInterrupt):
            self.run_cli('--task','all','--output',str(output))
        summary=self.read_json(output/'suite_result.json')
        self.assertEqual({task:r['status'] for task,r in summary.items()},
                         dict(first='success',second='interrupted',third='pending'))
        self.assertEqual(self.read_json(output/'second'/'result.json')['status'],'interrupted')
        self.assertTrue((output/'first'/'accepted'/'manifest.json').is_file())
        self.assertFalse((output/'third').exists())
        self.assertEqual(self.environment.close.call_count,2)

    def test_suite_summary_records_infrastructure_failure_and_continues(self):
        output=self.root/'suite'
        self.make_environment.side_effect=[RuntimeError('setup failed'),self.environment,self.environment]
        self.assertEqual(self.run_cli('--task','all','--output',str(output)),1)
        summary=self.read_json(output/'suite_result.json')
        self.assertEqual({task:r['status'] for task,r in summary.items()},
                         dict(first='infrastructure_error',second='success',third='success'))
        self.assertEqual(self.read_json(output/'first'/'result.json')['status'],'infrastructure_error')


class AnnotationMotionSpeedTests(unittest.TestCase):
    def follow(self, path, **speeds):
        """Record targets with an ideal hand that reaches each one in a tick."""
        config=RunConfig('task',Path('/tmp/unused'),**speeds)
        runtime=SimpleNamespace(target=pose(path[0]))
        runtime.tcp_pose=lambda:runtime.target.copy()
        controller=PrimitiveController(SimpleNamespace(runtime=runtime,control_timestep=.05),Mock(),config)
        targets=[]
        controller.step=lambda:targets.append(runtime.target.copy())
        controller.follow(path)
        return targets

    def test_default_translation_needs_fewer_control_intervals(self):
        path=[[0,0,1,1,0,0,0],[.4,0,1,1,0,0,0]]
        previous=self.follow(path,linear_speed_m_s=.08,angular_speed_rad_s=.7)
        faster=self.follow(path)
        self.assertEqual(len(previous),100)
        self.assertEqual(len(faster),40)
        self.assertEqual(faster[-1].tolist(),path[-1])

    def test_faster_follow_retains_prescribed_corner_and_rotation(self):
        path=[[0,0,1,1,0,0,0],[.2,0,1,1,0,0,0],[.2,.2,1,0,1,0,0]]
        targets=self.follow(path)
        self.assertTrue(any(p.tolist()==path[1] for p in targets))
        self.assertEqual(targets[-1].tolist(),path[-1])
        self.assertTrue(all(abs(p[1])<1e-12 or abs(p[0]-.2)<1e-12 for p in targets))
        self.assertTrue(all(abs(sum(p[3:]**2)-1)<1e-12 for p in targets))

    def test_articulated_handle_is_not_a_carried_object(self):
        env=SimpleNamespace(workspace=SimpleNamespace(all_objects={'bottle':object()},
                                                     articulations={'drawer':object()}))
        controller=PrimitiveController(env,Mock(),RunConfig('task',Path('/tmp/unused')))
        controller.wait=Mock()
        controller.grasped=lambda entity:True
        controller.dispatch('close',[],{'allowed_contacts':['drawer']})
        self.assertIsNone(controller.carried)
        controller.dispatch('close',[],{'allowed_contacts':['bottle']})
        self.assertEqual(controller.carried,'bottle')

    def test_motion_call_speed_is_bounded_and_recorded(self):
        import numpy as np
        config=RunConfig('task',Path('/tmp/unused'))
        start=pose([0,0,1,1,0,0,0])
        env=SimpleNamespace(runtime=SimpleNamespace(tcp_pose=lambda:start),
                            workspace=SimpleNamespace(all_objects={},articulations={}))
        for speed in (0,-1,float('nan'),.21):
            controller=PrimitiveController(env,Mock(),config)
            with self.assertRaisesRegex(ValueError,'linear_speed'):
                controller.dispatch('run',[[start.tolist(),start.tolist()]],{'linear_speed':speed})
        controller=PrimitiveController(env,Mock(),config)
        controller.follow=Mock()
        controller.dispatch('run',[[start.tolist(),start.tolist()]],{'linear_speed':.03})
        self.assertEqual(controller.constraints[0]['linear_speed_m_s'],.03)
        self.assertEqual(controller.follow.call_args.kwargs['linear_speed'],.03)

    def test_motion_speed_rejects_invalid_and_unreachable_rates(self):
        for name,limit in (('linear_speed_m_s',.25),('angular_speed_rad_s',1.5)):
            for value in (0,-1,float('nan'),float('inf'),limit+.01):
                with self.subTest(name=name,value=value),self.assertRaises(ValueError):
                    RunConfig('task',Path('/tmp/unused'),**{name:value})


class AnnotationLoopTests(unittest.TestCase):
    def test_fresh_repair_uses_prior_program_and_rejects_different_scene(self):
        with tempfile.TemporaryDirectory() as root:
            source=Path(root)/'old'; source.mkdir()
            context=dict(task='task',layout='layout01',style='style01',seed=0,initial_state_id='same')
            save(source/'context.json',context)
            run_annotation(RunConfig('task',source,max_attempts=1),context,
                           FakeCode(),FakeCritic(),FakeExecutor(['failed']))
            interrupted=source/'attempts'/'002'; interrupted.mkdir()
            save(interrupted/'report.json',dict(status='interrupted',reason='execution_interrupted'))
            save(interrupted/'candidate.json',dict(program_source='def main(api):\n    api.wait(9)\n'))
            code=Mock(wraps=FakeCode())
            output=Path(root)/'new'; output.mkdir()
            result=run_annotation(RunConfig('task',output),context,code,FakeCritic(),
                                  FakeExecutor(['accepted']),repair_from=source)
            self.assertEqual(result['status'],'success')
            _,previous,repair,history=code.generate.call_args.args
            self.assertIn('api.wait',previous.program_source)
            self.assertNotIn('wait(9)',previous.program_source)
            self.assertEqual(repair['report']['status'],'failed')
            self.assertIn('program_source',history[0])
            with self.assertRaisesRegex(ValueError,'different initial_state_id'):
                run_annotation(RunConfig('task',Path(root)/'bad'),dict(context,initial_state_id='other'),
                               code,FakeCritic(),FakeExecutor([]),repair_from=source)

    def test_interrupted_execution_is_saved_as_interrupted(self):
        from codesign.target_annotation.execution.executor import Executor
        with tempfile.TemporaryDirectory() as root:
            executor=Executor.__new__(Executor)
            executor.env=Mock()
            executor.env.runtime.time=0.
            executor.initial_state_id='initial'
            with patch('codesign.target_annotation.execution.executor.validate',side_effect=KeyboardInterrupt), self.assertRaises(KeyboardInterrupt):
                executor.execute(ProgramCandidate('def main(api):\n    pass\n'),1,Path(root))
            report=json.loads((Path(root)/'report.json').read_text())
            self.assertEqual(report['status'],'interrupted')
            self.assertEqual(report['reason'],'execution_interrupted')

    def run_case(self,statuses):
        directory=tempfile.TemporaryDirectory(); self.addCleanup(directory.cleanup)
        config=RunConfig('task',Path(directory.name))
        critic=FakeCritic(); executor=FakeExecutor(statuses)
        result=run_annotation(config,{},FakeCode(),critic,executor)
        return result,critic,executor,config

    def test_first_success_exports_without_critic(self):
        result,critic,executor,config=self.run_case(['accepted'])
        self.assertEqual(result['status'],'success')
        self.assertEqual(critic.calls,0)
        self.assertTrue((config.output/'accepted'/'manifest.json').is_file())

    def test_repair_then_success(self):
        result,critic,executor,config=self.run_case(['failed','accepted'])
        self.assertEqual(result['attempts'],2)
        self.assertEqual(critic.calls,1)
        self.assertTrue((config.output/'attempts'/'002'/'program.diff').is_file())

    def test_no_sixth_attempt_or_failed_export(self):
        result,critic,executor,config=self.run_case(['failed']*6)
        self.assertEqual(result['status'],'attempts_exhausted')
        self.assertEqual(executor.calls,5)
        self.assertEqual(critic.calls,4)
        self.assertFalse((config.output/'accepted').exists())

    def test_infrastructure_stops_immediately(self):
        result,critic,executor,_=self.run_case(['infrastructure_error'])
        self.assertEqual(result['status'],'infrastructure_error')
        self.assertEqual(critic.calls,0)

    def test_critic_failure_falls_back_through_five_attempts(self):
        with patch.object(FakeCritic,'diagnose',side_effect=ValueError('bad evidence')):
            result,_,executor,config=self.run_case(['failed']*5)
        self.assertEqual(result['status'],'attempts_exhausted')
        self.assertEqual(executor.calls,5)
        repair=json.loads((config.output/'attempts'/'001'/'repair_plan.json').read_text())
        self.assertIn('bad evidence',repair['critic_error'])

    def test_invalid_attempt_limit(self):
        with self.assertRaises(ValueError):
            RunConfig('task',Path('/tmp/unused'),max_attempts=6)

    def test_assertion_is_not_optimized_away(self):
        calls=[]
        scope={'_assert':lambda *args:calls.append(args)}
        exec(validate('def main(api):\n    assert False, "failed"\n'),scope)
        scope['main'](None)
        self.assertEqual(calls,[(False,'failed',2)])

    def test_invalid_program_rejected_before_execution(self):
        with self.assertRaises(SyntaxError):
            validate('def broken(')
        with self.assertRaises(ValueError):
            validate('print("missing main")')

    def test_pose_rejects_invalid_values(self):
        for p in ([0,0,0,0,0,0,0],[float('nan'),0,0,1,0,0,0]):
            with self.assertRaises(ValueError):
                pose(p)

    def test_antipodal_quaternion_interpolation(self):
        samples=interpolate([0,0,0,1,0,0,0],[.01,0,0,-1,0,0,0])
        self.assertTrue(all(angle(samples[0],sample)==0 for sample in samples))
        self.assertEqual(samples[-1][0],.01)


class AnnotationTransferPlannerTests(unittest.TestCase):
    def planner(self):
        from codesign.target_annotation.primitives.motion import CollisionPlanner
        return CollisionPlanner.__new__(CollisionPlanner)

    def test_blocked_endpoint_is_reported_without_search(self):
        planner=self.planner()
        planner.valid=Mock(side_effect=[True,False])
        planner.edge=Mock()
        with self.assertRaisesRegex(RuntimeError,'goal is in collision'):
            planner.plan([0,0,0,1,0,0,0],[1,0,0,1,0,0,0])
        planner.edge.assert_not_called()

    def test_clearance_route_checks_every_segment(self):
        planner=self.planner()
        planner.valid=lambda p: True
        # Obstacle occupies the middle of the direct route below z=.08.
        planner.edge=lambda a,b: all(not (.4<p[0]<.6 and p[2]<.08) for p in interpolate(a,b))
        path=planner.plan([0,0,0,1,0,0,0],[1,0,0,1,0,0,0])
        self.assertGreater(len(path),2)
        self.assertTrue(all(planner.edge(a,b) for a,b in zip(path,path[1:])))


class RepresentativeEvaluationTests(unittest.TestCase):
    def test_ten_isolated_tasks_and_partial_failures_are_summarized(self):
        from codesign.target_annotation import evaluate
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/'evaluation'
            commands=[]
            def run(command,**kwargs):
                commands.append(command)
                target=Path(command[command.index('--output')+1])
                target.mkdir()
                status='attempts_exhausted' if 'open_top_drawer' in command else 'success'
                save(target/'result.json',dict(status=status,attempts=5 if status!='success' else 1,
                                               replay_verified=status=='success'))
                return SimpleNamespace(returncode=1 if status!='success' else 0)
            with patch('sys.argv',['evaluate','--output',str(output),'--workers','2','--replay']), \
                 patch.object(evaluate.subprocess,'run',side_effect=run),patch('builtins.print'):
                self.assertEqual(evaluate.main(),1)
            self.assertEqual(len(commands),10)
            self.assertTrue(all(command[command.index('--max-attempts')+1]=='5' for command in commands))
            summary=json.loads((output/'summary.json').read_text())
            self.assertEqual({suite:len(tasks) for suite,tasks in summary.items()},
                             {'workstation_assistant':5,'pantry_assistant':5})
            self.assertEqual(summary['workstation_assistant']['open_top_drawer']['status'],'attempts_exhausted')


class AnnotationCodeTransportTests(unittest.TestCase):
    def test_exhausted_client_failure_is_not_retried_by_code_agent(self):
        import httpx
        from openai import InternalServerError
        from codesign.target_annotation.agents.code import CodeAgent
        response=httpx.Response(504,request=httpx.Request('POST','https://example.invalid'))
        error=InternalServerError('gateway timeout',response=response,body={'retry_after':2})
        client=Mock()
        client.complete.side_effect=error
        with self.assertRaises(InternalServerError):
            CodeAgent(client,()).generate({},None,None,[])
        self.assertEqual(client.complete.call_count,1)

    def test_permanent_generation_failure_is_not_retried(self):
        import httpx
        from openai import AuthenticationError
        from codesign.target_annotation.agents.code import CodeAgent
        response=httpx.Response(401,request=httpx.Request('POST','https://example.invalid'))
        client=Mock()
        client.complete.side_effect=AuthenticationError('unauthorized',response=response,body=None)
        with self.assertRaises(AuthenticationError):
            CodeAgent(client,()).generate({},None,None,[])
        self.assertEqual(client.complete.call_count,1)
