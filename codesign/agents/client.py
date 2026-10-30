"""Bounded population search with independent designer and critic agents."""

import json
from utils.agents.client import OpenAIAgentClient, image_content
from .prompts import design_prompt
from ..tools.schemas import TOOLS, tool

BATCH_TOOL = tool('propose_designs', 'Propose exactly three complete, distinct designs for evaluation.', {
    'designs': dict(type='array', minItems=3, maxItems=3, items=TOOLS[0]['parameters']),
}, ['designs'])
CRITIC_TOOL = tool('select_best', 'Rank exactly three candidate IDs, best first, with evaluation-based reasoning.', {
    'candidate_ids': dict(type='array', minItems=3, maxItems=3, uniqueItems=True, items=dict(type='string')),
    'reason': dict(type='string'),
}, ['candidate_ids', 'reason'])
CRITIC_PROMPT = '''You are an independent robot design critic. Compare the incumbent best three
with three newly evaluated designs using only the supplied evaluation evidence.
Rank valid designs before invalid designs, then all-target passing designs, then more satisfied
targets, then fewer modules. Resolve ties using pose errors, collision diagnostics and robustness.
Return exactly three distinct IDs in best-first order via select_best, explaining your comparison.
Do not claim physical task success: these evaluations certify independent endpoint IK only.'''


def quality(candidate):
    """Objective ordering; critic breaks ties without discarding measured improvements."""
    result = candidate['evaluation']
    return (bool(result.get('valid')), bool(result.get('satisfied')),
            sum(bool(row.get('satisfied')) for row in result.get('targets', [])),
            -result.get('module_count', 10**9))


class DesignAgent:
    """Keep three evaluated designs; replace model context at every generation."""

    def __init__(self, args, tools, viewer, client=None, critic_client=None):
        self.args, self.tools, self.viewer = args, tools, viewer
        self.owns_client = client is None
        self.owns_critic = critic_client is None
        def make_client(role):
            return OpenAIAgentClient(
                (getattr(args, 'critic_model', None) or args.model) if role == 'critic' else args.model,
                timeout=args.timeout, max_output_tokens=args.max_output_tokens,
                reasoning_effort=args.reasoning_effort, observer=self.observe, role=role)
        self.client = client if client is not None else make_client('designer')
        self.critic = critic_client if critic_client is not None else make_client('critic')
        self.best_designs = []
        self.progress = []
        self.request_count = 0

    def observe(self, update):
        update = dict(update)
        self.viewer.event(update.pop('event'), **update)

    def result_message(self, name, result):
        content = [dict(type='input_text', text=json.dumps(dict(tool=name, result=result)))]
        paths = list(result.get('images', []))
        for target in result.get('targets', []):
            paths.extend(target.get('images', []))
        for path in dict.fromkeys(paths):
            content.extend(image_content(path, (self.tools.output / path).read_bytes()))
        return dict(role='user', content=content)

    def decision(self, client, role, prompt, messages, schema, turn):
        """Retry malformed decisions without executing partial candidate batches."""
        feedback = []
        for attempt in range(3):
            inputs = [dict(role='developer', content=prompt), *messages, *feedback]
            options = dict(tools=[schema], parallel_tool_calls=False, tool_choice='required')
            request = client.build_request(prompt, inputs, **options)
            self.request_count += 1
            with (self.tools.output / 'requests.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(turn=turn, role=role, attempt=attempt, request=request)) + '\n')
            response = client.request(prompt, inputs, **options, event_payload=dict(
                turn=turn, agent_role=role, request_file='requests.jsonl', request_line=self.request_count,
                message_count=len(inputs)))
            try:
                calls = [item for item in (response.output or []) if item.type == 'function_call']
                if len(calls) != 1 or calls[0].name != schema['name']:
                    raise ValueError(f"Call exactly one {schema['name']} tool")
                value = json.loads(calls[0].arguments)
                if role == 'designer':
                    designs = value['designs']
                    if not isinstance(designs, list) or len(designs) != 3:
                        raise ValueError('Provide exactly three designs')
                    for design in designs:
                        if (not isinstance(design, dict) or set(design) != {'robot_yaml', 'mount_yaml', 'assignments'}
                                or not isinstance(design['robot_yaml'], dict) or not design['robot_yaml']
                                or not all(isinstance(v, str) and v.strip() for v in design['robot_yaml'].values())
                                or not isinstance(design['mount_yaml'], str) or not design['mount_yaml'].strip()
                                or not isinstance(design['assignments'], dict)):
                            raise ValueError('Each design needs complete robot_yaml, mount_yaml and assignments')
                    if len({json.dumps(d, sort_keys=True) for d in designs}) != 3:
                        raise ValueError('The three proposals must be distinct')
                else:
                    ids = value['candidate_ids']
                    if (not isinstance(ids, list) or len(ids) != 3 or not all(isinstance(i, str) for i in ids)
                            or len(set(ids)) != 3 or not set(ids) <= self.pool_ids
                            or not isinstance(value['reason'], str)):
                        raise ValueError('Select three distinct IDs from the candidate pool and explain why')
                return value
            except (ValueError, KeyError, TypeError) as exc:
                feedback = [dict(role='user', content=f'Invalid decision: {exc}. Retry the complete tool call.')]
                self.viewer.event('agent_recovery', turn=turn, role=role, error=str(exc))
        raise RuntimeError(f'{role} failed to return a valid decision after three attempts')

    def evaluate(self, design):
        self.viewer.event('tool_start', name='submit', arguments=json.dumps(design))
        try:
            result = self.tools.submit(**design)
        except Exception as exc:
            result = dict(valid=False, satisfied=False, error=f'{type(exc).__name__}: {exc}')
        self.viewer.event('tool_result', name='submit', **result)
        return result

    def run(self, initial_result=None):
        try:
            context = dict(**self.tools.context, max_turns=self.args.max_turns,
                           regions=self.tools.regions(), cameras=self.tools.camera_names)
            prompt = design_prompt() + '\nTASK INSTANCE AND REQUIRED TARGETS:\n' + json.dumps(context)
            if initial_result is None:
                cameras = list(self.tools.camera_names) or ['overview']
                initial_result = dict(images=[p for c in cameras for p in self.tools.view(c)['images']], camera_names=cameras)
            initial_message = self.result_message('initial_observation', initial_result)
            for turn in range(1, self.args.max_turns + 1):
                messages = [initial_message, dict(role='user', content=json.dumps(dict(
                    turn=turn, remaining_turns=self.args.max_turns-turn+1, best_designs=self.best_designs)))]
                proposals = self.decision(self.client, 'designer', prompt, messages, BATCH_TOOL, turn)['designs']
                candidates = []
                for index, design in enumerate(proposals, 1):
                    result = self.evaluate(design)
                    candidates.append(dict(id=f't{turn}-d{index}', design=result.get('design', design), evaluation=result))
                pool = self.best_designs + candidates
                self.pool_ids = {c['id'] for c in pool}
                critique = self.decision(self.critic, 'critic', CRITIC_PROMPT,
                    [dict(role='user', content=json.dumps(dict(incumbents=self.best_designs, challengers=candidates)))], CRITIC_TOOL, turn)
                preference = {cid: 3-i for i, cid in enumerate(critique['candidate_ids'])}
                previous = self.best_designs
                self.best_designs = sorted(pool, key=lambda c: (*quality(c), preference.get(c['id'], 0)), reverse=True)[:3]
                row = dict(turn=turn, candidates=candidates, best_designs=self.best_designs, critic=critique,
                           objective_guard_applied=[c['id'] for c in self.best_designs] != critique['candidate_ids'],
                           improved=bool(previous and quality(self.best_designs[0]) > quality(previous[0])),
                           best_quality=quality(self.best_designs[0]))
                self.progress.append(row)
                (self.tools.output / 'search_state.json').write_text(json.dumps(dict(best_designs=self.best_designs, turns=self.progress), indent=2))
                self.viewer.event('population_selected', **row)
                print(f"Turn {turn}: best={self.best_designs[0]['id']} quality={row['best_quality']} improved={row['improved']}", flush=True)
            # Restore and re-evaluate the winning source; the last tested challenger need not win.
            winner = self.best_designs[0]
            if not winner['evaluation'].get('satisfied'):
                raise RuntimeError('Design turn budget exhausted without a passing design; see search_state.json')
            restored = self.evaluate(winner['design'])
            if not restored.get('satisfied'):
                raise RuntimeError('Best design failed restoration evaluation; see search_state.json')
            result = self.tools.finish()
            self.viewer.event('tool_result', name='finish', **result)
            if not result.get('finished'):
                raise RuntimeError('Best design could not be finalized')
            return dict(result, best_candidate_id=winner['id'], search_turns=len(self.progress))
        finally:
            if self.owns_client:
                self.client.close()
            if self.owns_critic:
                self.critic.close()
