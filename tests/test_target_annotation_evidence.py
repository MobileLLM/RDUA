"""Critic capture selection, camera merging and in-memory executor handoff."""
from __future__ import annotations

from io import BytesIO
import base64
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import httpx
import numpy as np
from openai import OpenAI
from PIL import Image

from codesign.target_annotation.agents.critic import CriticAgent
from codesign.target_annotation.execution.executor import Executor
from codesign.target_annotation.models import ExecutionReport, ProgramCandidate, RunConfig
from codesign.target_annotation.recording.evidence import CRITIC_IMAGE_MAX_SIDE, select_evidence
from codesign.target_annotation.recording.recorder import Recorder
from utils.agents.client import OpenAIAgentClient
from utils.agents.models import AgentResponseError


class CriticEvidenceTests(unittest.TestCase):
    def setUp(self):
        """Capture synthetic camera colors using the production recorder."""
        self.root=Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.config=RunConfig('task',self.root)
        self.pixels={camera:np.zeros((16,16,3),dtype=np.uint8)
                     for camera in ('camera_3','camera_1','camera_2')}
        pose=np.array([0.,0.,1.,1.,0.,0.,0.])
        self.runtime=SimpleNamespace(time=0.,target=pose,tcp_pose=lambda:pose.copy(),
                                     camera_ids=tuple(self.pixels),
                                     capture_camera=lambda camera:SimpleNamespace(rgb=self.pixels[camera]))
        self.env=SimpleNamespace(runtime=self.runtime)
        self.writer=Mock()
        self.enterContext(patch('codesign.target_annotation.recording.recorder.imageio.get_writer',
                                return_value=self.writer))
        self.recorder=Recorder(self.env,self.root,self.config,1)
        self.addCleanup(self.recorder.close)

    def capture(self,count):
        """Encode capture index and camera identity directly in the pixels."""
        for index in range(count):
            self.runtime.time=index*.25
            self.recorder.step_id=f'step_{index}'
            for camera,pixels in self.pixels.items():
                pixels[:]=[index,int(camera[-1])*50,0]
            self.recorder.capture()

    def test_last_five_before_ten_before_are_synchronized_and_memory_is_bounded(self):
        self.capture(16)
        self.recorder.capture(force=True)  # Same timestamp must not create another capture.
        for pixels in self.pixels.values():
            pixels[:]=255  # Capture owns its pixels even if the renderer reuses buffers.
        self.assertEqual(len(self.recorder.recent_frames),11)
        evidence,images=select_evidence(self.root,self.recorder.recent_frames)
        self.assertEqual([image.step for image in images],[15,10,5])
        self.assertEqual([frame['frames_before_end'] for frame in evidence['frames']],[0,5,10])
        self.assertEqual([frame['time'] for frame in evidence['frames']],[3.75,2.5,1.25])
        for image in images:
            self.assertEqual(image.pixels.shape,(40,48,3))
            for panel,camera in enumerate((1,2,3)):
                np.testing.assert_array_equal(image.pixels[30,panel*16+8],[image.step,camera*50,0])
        manifest=[json.loads(line) for line in (self.root/'frames.jsonl').read_text().splitlines()]
        self.assertEqual(len(manifest),48)
        self.assertTrue(all('video' in frame and 'path' not in frame for frame in manifest))
        self.assertFalse((self.root/'frames').exists())
        self.assertEqual(list(self.root.rglob('*.png')),[])

    def test_short_recordings_omit_unavailable_offsets(self):
        for count,expected in ((0,[]),(1,[0]),(5,[4]),(6,[5,0]),(10,[9,4]),(11,[10,5,0])):
            with self.subTest(count=count):
                self.recorder.recent_frames.clear()
                self.recorder.last_capture=None
                self.recorder.next_capture=0.
                self.capture(count)
                evidence,images=select_evidence(self.root,self.recorder.recent_frames)
                self.assertEqual([int(image.pixels[30,8,0]) for image in images],expected)
                self.assertEqual(evidence['execution_video_available'],bool(count))

    def test_critic_sends_exactly_three_merged_pngs_over_transport(self):
        self.capture(16)
        requests=[]
        result=dict(failure_category='grasp',observations=[dict(evidence_ids=['capture_15'],description='Stopped')],
                    hypotheses=[],edits=[],preserve_steps=[],checks_next_attempt=[])

        def respond(request):
            """Accept a real SDK request without an external model call."""
            requests.append(json.loads(request.content))
            response=dict(id='resp_test',created_at=0,model='test',object='response',
                status='completed',output=[dict(id='msg_test',type='message',role='assistant',status='completed',
                content=[dict(type='output_text',text=json.dumps(result),annotations=[])])])
            event=dict(type='response.completed',sequence_number=0,response=response)
            return httpx.Response(200,headers={'content-type':'text/event-stream'},
                                  text='data: '+json.dumps(event)+'\n\n')

        sdk=OpenAI(api_key='test-only',http_client=httpx.Client(transport=httpx.MockTransport(respond)))
        self.addCleanup(sdk.close)
        client=OpenAIAgentClient('test',client=sdk,image_max_side=CRITIC_IMAGE_MAX_SIDE)
        critic=CriticAgent(client,())
        report=ExecutionReport('failed','test',1)
        self.assertEqual(critic.diagnose({},ProgramCandidate('def main(api): pass'),report,[],self.root,
                                        self.recorder.recent_frames),result)
        parts=requests[0]['input'][0]['content']
        images=[part for part in parts if part['type']=='input_image']
        self.assertEqual(len(images),3)
        for part,index in zip(images,(15,10,5),strict=True):
            with Image.open(BytesIO(base64.b64decode(part['image_url'].split(',',1)[1]))) as image:
                self.assertEqual(image.size,(48,40))
                self.assertEqual(image.getpixel((8,30)),(index,50,0))
        self.assertFalse(list(self.root.rglob('*.png')))

    def test_critic_can_cite_individual_camera_frame(self):
        self.capture(1)
        result=dict(failure_category='grasp',observations=[
            dict(evidence_ids=['camera_1_frame_0'],description='Visible hand')],
            hypotheses=[],edits=[],preserve_steps=[],checks_next_attempt=[])
        client=Mock()
        client.complete.return_value=result
        critic=CriticAgent(client,())
        self.assertEqual(critic.diagnose({},ProgramCandidate('def main(api): pass'),
            ExecutionReport('failed','test',1),[],self.root,self.recorder.recent_frames),result)
        self.assertEqual(client.complete.call_count,1)

    def test_boundary_citations_resolve_only_to_supplied_measurements(self):
        self.capture(1)
        (self.root/'boundary_states.json').write_text(json.dumps([
            dict(step_id='close',phase='exit',state={'fingers':{'jaw':.01}})]))
        result=dict(failure_category='grasp',observations=[
            dict(evidence_ids=['boundary_index:0'],description='Measured jaw opening')],
            hypotheses=[],edits=[],preserve_steps=[],checks_next_attempt=[])
        client=Mock()
        client.complete.return_value=result
        critic=CriticAgent(client,())
        diagnosed=critic.diagnose({},ProgramCandidate('def main(api): pass'),
            ExecutionReport('failed','test',1),[],self.root,self.recorder.recent_frames)
        self.assertEqual(diagnosed['observations'][0]['evidence_ids'],['boundary_0'])
        self.assertIn('boundary_0',json.loads(client.complete.call_args.args[1])['valid_evidence_ids'])
        result['observations'][0]['evidence_ids']=['boundary_index:99']
        with self.assertRaisesRegex(ValueError,'invalid after one correction'):
            critic.diagnose({},ProgramCandidate('def main(api): pass'),
                ExecutionReport('failed','test',1),[],self.root,self.recorder.recent_frames)

    def test_boundary_measurements_retain_original_indices(self):
        states=[dict(step_id=f'step_{i}',phase='exit',state={'fingers':{'jaw':i}}) for i in range(9)]
        (self.root/'boundary_states.json').write_text(json.dumps(states))
        evidence,_=select_evidence(self.root,())
        self.assertEqual([entry['boundary_index'] for entry in evidence['boundary_states']],list(range(3,9)))
        self.assertEqual(evidence['boundary_states'][-1]['state']['fingers']['jaw'],8)

    def test_invalid_domain_schema_receives_format_correction(self):
        self.capture(1)
        result=dict(failure_category='syntax',observations=[],hypotheses=[],edits=[],
                    preserve_steps=[],checks_next_attempt=[])
        client=Mock()
        client.complete.side_effect=[{},result]
        critic=CriticAgent(client,self.recorder.recent_frames[0].views)
        self.assertEqual(critic.diagnose({},ProgramCandidate('invalid'),
            ExecutionReport('failed','syntax',1),[],self.root),result)
        self.assertEqual(client.complete.call_count,2)
        self.assertEqual(json.loads(client.complete.call_args.args[1])['format_correction'],'Missing failure_category')

    def test_exhausted_generation_is_not_retried_as_schema_correction(self):
        self.capture(1)
        client=Mock()
        client.complete.side_effect=AgentResponseError('generation retries exhausted')
        critic=CriticAgent(client,self.recorder.recent_frames[0].views)
        with self.assertRaisesRegex(AgentResponseError,'retries exhausted'):
            critic.diagnose({},ProgramCandidate('invalid'),ExecutionReport('failed','test',1),[],self.root)
        self.assertEqual(client.complete.call_count,1)

    def test_no_execution_frames_uses_one_merged_initial_image(self):
        self.capture(1)
        client=Mock()
        client.complete.return_value=dict(failure_category='syntax',observations=[],hypotheses=[],edits=[],
                                          preserve_steps=[],checks_next_attempt=[])
        critic=CriticAgent(client,self.recorder.recent_frames[0].views)
        critic.diagnose({},ProgramCandidate('invalid'),ExecutionReport('failed','syntax',1),[],self.root)
        payload=json.loads(client.complete.call_args.args[1])
        group,images=client.complete.call_args.args[2][0]
        self.assertEqual(group,'initial')
        self.assertEqual(len(images),1)
        self.assertEqual(images[0].pixels.shape,(40,48,3))
        self.assertFalse(payload['evidence']['execution_video_available'])

    def test_executor_hands_off_final_captures_and_clears_previous_attempt(self):
        self.runtime.data=SimpleNamespace(qpos=np.zeros(1),qvel=np.zeros(1),
                                          mocap_pos=np.zeros((1,3)),mocap_quat=np.array([[1.,0.,0.,0.]]))
        self.env.reset=Mock()
        self.env._current_evaluation=lambda:SimpleNamespace(success=False,metrics={})
        executor=Executor(self.env,self.config)
        with patch('codesign.target_annotation.execution.executor.worker_command',side_effect=RuntimeError('test stop')):
            executor.execute(ProgramCandidate('def main(api): pass'),1,self.root/'attempt1')
        self.assertEqual(len(executor.critic_frames),1)
        self.assertEqual(len(executor.critic_frames[0].views),3)
        executor.execute(ProgramCandidate('def broken('),2,self.root/'attempt2')
        self.assertEqual(executor.critic_frames,())
        self.assertFalse(list(self.root.rglob('*.png')))
