"""Population selection, bounded context, and winner restoration."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
from codesign.agents.client import DesignAgent


def design(i):
    return dict(robot_yaml={'hardware': f'design {i}'}, mount_yaml='mount', assignments={'target': 'arm'})


class Client:
    def __init__(self, decisions, name):
        self.decisions = iter(decisions)
        self.name = name
        self.messages = []

    def build_request(self, prompt, messages, **options):
        return dict(instructions=prompt, input=messages, **options)

    def request(self, prompt, messages, **options):
        self.messages.append(json.loads(json.dumps(messages)))
        value = next(self.decisions)
        return SimpleNamespace(output=[] if value is None else [SimpleNamespace(
            type='function_call', name=self.name, arguments=json.dumps(value))])


def test_population_context_guard_and_restoration():
    with TemporaryDirectory() as temp:
        tools = SimpleNamespace(output=Path(temp), context={'targets': ['target']}, regions=lambda: [], camera_names=[])
        submissions = []
        def submit(**source):
            submissions.append(source)
            i = int(source['robot_yaml']['hardware'].split()[-1])
            return dict(valid=True, satisfied=True, module_count=i, targets=[dict(satisfied=True)], design=source)
        tools.submit = submit
        tools.finish = Mock(return_value={'finished': True})
        designer = Client([dict(designs=[design(i) for i in group]) for group in
                           ([9, 8, 7], [6, 10, 11], [12, 13, 14])], 'propose_designs')
        critic = Client([dict(candidate_ids=ids, reason='comparison') for ids in
                         (['t1-d3', 't1-d2', 't1-d1'], ['t2-d2', 't2-d3', 't1-d1'],
                          ['t3-d1', 't3-d2', 't3-d3'])], 'select_best')
        with patch('codesign.agents.client.design_prompt', return_value='schema spec'):
            agent = DesignAgent(SimpleNamespace(max_turns=3), tools, Mock(), designer, critic)
            assert agent.run({'images': []})['finished']
        assert len(submissions) == 10
        assert submissions[-1] == design(6)
        assert [c['evaluation']['module_count'] for c in agent.best_designs] == [6, 7, 8]
        assert [r['improved'] for r in agent.progress] == [False, True, False]
        assert len(critic.messages) == 3
        for index, messages in enumerate(designer.messages):
            assert len(messages) == 3
            state = json.loads(messages[-1]['content'])
            assert len(state['best_designs']) == (0 if index == 0 else 3)
            assert messages[0]['role'] == 'developer'
        assert 'design 9' not in json.dumps(designer.messages[2])
        assert 'design 10' not in json.dumps(designer.messages[2])
        saved = json.loads((Path(temp) / 'search_state.json').read_text())
        assert len(saved['turns']) == 3


@pytest.mark.parametrize('bad', [None, {'designs': [design(1)]}, {'designs': [design(1)]*3}])
def test_malformed_batch_is_retried_without_partial_execution(bad):
    with TemporaryDirectory() as temp:
        tools = SimpleNamespace(output=Path(temp), context={}, regions=lambda: [], camera_names=[],
            submit=Mock(return_value=dict(valid=False, satisfied=False)), finish=Mock())
        designer = Client([bad, dict(designs=[design(i) for i in range(3)])], 'propose_designs')
        critic = Client([dict(candidate_ids=['t1-d1', 't1-d2', 't1-d3'], reason='all invalid')], 'select_best')
        with patch('codesign.agents.client.design_prompt', return_value='spec'):
            agent = DesignAgent(SimpleNamespace(max_turns=1), tools, Mock(), designer, critic)
            with pytest.raises(RuntimeError, match='without a passing design'):
                agent.run({'images': []})
        assert tools.submit.call_count == 3
        tools.finish.assert_not_called()
        assert len(agent.best_designs) == 3


def test_invalid_critic_ids_retry_and_restoration_failure():
    with TemporaryDirectory() as temp:
        tools = SimpleNamespace(output=Path(temp), context={}, regions=lambda: [], camera_names=[],
            submit=Mock(side_effect=[dict(valid=True, satisfied=True, module_count=3)]*3 +
                        [dict(valid=False, satisfied=False)]), finish=Mock())
        designer = Client([dict(designs=[design(i) for i in range(3)])], 'propose_designs')
        critic = Client([dict(candidate_ids=['unknown']*3, reason='bad'),
                         dict(candidate_ids=['t1-d1', 't1-d2', 't1-d3'], reason='tie')], 'select_best')
        with patch('codesign.agents.client.design_prompt', return_value='spec'):
            with pytest.raises(RuntimeError, match='restoration'):
                DesignAgent(SimpleNamespace(max_turns=1), tools, Mock(), designer, critic).run({'images': []})
        tools.finish.assert_not_called()
        assert len(critic.messages) == 2


def test_initial_images_and_full_specification_are_rebuilt():
    from byorobotsim.envs import view_dsl_schema
    with TemporaryDirectory() as temp:
        output = Path(temp)
        for name in ('front.png', 'side.png'):
            (output / name).write_bytes(b'png')
        tools = SimpleNamespace(output=output, context={'targets': ['exact_target_id']},
            regions=lambda: [], camera_names=['front', 'side'],
            view=lambda camera: dict(images=[camera + '.png']),
            submit=Mock(return_value=dict(valid=True, satisfied=True, module_count=3)),
            finish=Mock(return_value=dict(finished=True)))
        designer = Client([dict(designs=[design(i) for i in range(3)])]*2, 'propose_designs')
        critic = Client([dict(candidate_ids=['t1-d1', 't1-d2', 't1-d3'], reason='tie')]*2, 'select_best')
        DesignAgent(SimpleNamespace(max_turns=2), tools, Mock(), designer, critic).run()
        recorded = [json.loads(line) for line in (output / 'requests.jsonl').read_text().splitlines()]
        assert [r['role'] for r in recorded] == ['designer', 'critic', 'designer', 'critic']
        for messages in designer.messages:
            assert view_dsl_schema('robot') in messages[0]['content']
            assert view_dsl_schema('mount') in messages[0]['content']
            assert 'exact_target_id' in messages[0]['content']
            assert sum(c['type'] == 'input_image' for c in messages[1]['content']) == 2


def test_no_tool_calls_exhaust_bounded_retry_budget():
    with TemporaryDirectory() as temp:
        tools = SimpleNamespace(output=Path(temp), context={}, regions=lambda: [], camera_names=[],
                                submit=Mock(), finish=Mock())
        designer = Client([None]*3, 'propose_designs')
        critic = Client([], 'select_best')
        with patch('codesign.agents.client.design_prompt', return_value='spec'):
            with pytest.raises(RuntimeError, match='three attempts'):
                DesignAgent(SimpleNamespace(max_turns=2), tools, Mock(), designer, critic).run({'images': []})
        assert len(designer.messages) == 3
        tools.submit.assert_not_called()
        tools.finish.assert_not_called()
