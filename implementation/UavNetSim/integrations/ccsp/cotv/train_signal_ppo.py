"""Short on-policy PPO trial for the real CCSP353 signal environment."""
import argparse
import json
import random
from pathlib import Path

import torch
from torch import nn
from torch.distributions import Categorical

from .audit_training import audit
from .signal_env import SignalEnv


class ActorCritic(nn.Module):
    def __init__(self, observation_size=SignalEnv.observation_size):
        super().__init__()
        self.body = nn.Sequential(nn.Linear(observation_size, 64), nn.Tanh(),
                                  nn.Linear(64, 64), nn.Tanh())
        self.actor = nn.Linear(64, 2)
        self.critic = nn.Linear(64, 1)

    def forward(self, observation):
        features = self.body(observation)
        return self.actor(features), self.critic(features).squeeze(-1)


def ppo_update(model, optimizer, trajectory, bootstrap, gamma=.99, gae_lambda=.95,
               clip=.2, epochs=4):
    initial_parameters = [parameter.detach().clone() for parameter in model.parameters()]
    rewards = [row['reward'] / 10. for row in trajectory]
    values = [row['value'] for row in trajectory] + [bootstrap]
    advantages = [0.] * len(trajectory)
    gae = 0.
    for t in reversed(range(len(trajectory))):
        delta = rewards[t] + gamma * values[t+1] - values[t]
        gae = delta + gamma * gae_lambda * gae
        advantages[t] = gae
    observations = torch.tensor([row['observation'] for row in trajectory], dtype=torch.float32)
    actions = torch.tensor([row['action'] for row in trajectory], dtype=torch.long)
    old_logprobs = torch.tensor([row['logprob'] for row in trajectory], dtype=torch.float32)
    advantages = torch.tensor(advantages, dtype=torch.float32)
    returns = advantages + torch.tensor(values[:-1], dtype=torch.float32)
    normalized = (advantages - advantages.mean()) / (advantages.std(unbiased=False) + 1e-8)
    for _ in range(epochs):
        logits, predicted = model(observations)
        distribution = Categorical(logits=logits)
        ratio = (distribution.log_prob(actions) - old_logprobs).exp()
        policy_loss = -torch.min(ratio * normalized,
                                 ratio.clamp(1-clip, 1+clip) * normalized).mean()
        value_loss = (predicted - returns).square().mean()
        loss = policy_loss + .5 * value_loss - .01 * distribution.entropy().mean()
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(model.parameters(), .5)
        optimizer.step()
    return dict(policy_loss=float(policy_loss.detach()),
                value_loss=float(value_loss.detach()),
                parameter_delta=sum(float((after.detach() - before).abs().sum())
                    for after, before in zip(model.parameters(), initial_parameters)))


def rollout(env, model, seed, train, flow_veh_h_lane=None):
    observation, reset_info = env.reset(seed, flow_veh_h_lane=flow_veh_h_lane)
    trajectory = []
    actions = []
    done = False
    while not done:
        with torch.no_grad():
            logits, value = model(torch.tensor(observation, dtype=torch.float32))
            distribution = Categorical(logits=logits)
            action = distribution.sample() if train else logits.argmax()
            logprob = distribution.log_prob(action)
        next_observation, reward, done, info = env.step(int(action))
        trajectory.append(dict(observation=observation, action=int(action),
                               value=float(value), logprob=float(logprob), reward=reward))
        actions.append(int(action))
        observation = next_observation
    with torch.no_grad():
        _, bootstrap = model(torch.tensor(observation, dtype=torch.float32))
    env.close()
    report = audit(reset_info['output'])
    Path(reset_info['output'], 'audit.json').write_text(json.dumps(report, indent=2) + '\n')
    return trajectory, float(bootstrap), dict(seed=seed,
        flow_veh_h_lane=flow_veh_h_lane or env.settings['flow_veh_h_lane'],
        output=reset_info['output'], reward=info['episode_reward'],
        steps=len(trajectory), action_counts={str(a): actions.count(a) for a in (0, 1)},
        signal_switches=json.loads(Path(reset_info['output'], 'manifest.json').read_text())['signal_switches'],
        audit_passed=report['passed'], checks=report['checks'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--train-seeds', type=int, nargs='+', default=[701, 702])
    parser.add_argument('--eval-seed', type=int, default=901)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--flow-veh-h-lane', type=float, default=120.)
    parser.add_argument('--resolution', type=int, default=1920)
    parser.add_argument('--imgsz', type=int, default=1920)
    parser.add_argument('--device', default='0')
    args = parser.parse_args()
    if args.eval_seed in args.train_seeds or len(set(args.train_seeds)) != len(args.train_seeds):
        parser.error('Training and evaluation seeds must be distinct')
    if args.output.exists():
        parser.error('Output directory must be new')
    args.output.mkdir(parents=True)
    random.seed(353)
    torch.manual_seed(353)
    torch.set_num_threads(1)
    model = ActorCritic()
    optimizer = torch.optim.Adam(model.parameters(), lr=3e-4)
    summary = dict(settings=dict(seconds=args.seconds, flow_veh_h_lane=args.flow_veh_h_lane,
        resolution=args.resolution, imgsz=args.imgsz, all_red_s=29.,
        train_seeds=args.train_seeds, eval_seed=args.eval_seed), training=[])
    with SignalEnv(args.output/'episodes', seconds=args.seconds,
                   flow_veh_h_lane=args.flow_veh_h_lane, resolution=args.resolution,
                   imgsz=args.imgsz, device=args.device,
                   signal_policy_label='ppo') as env:
        for seed in args.train_seeds:
            trajectory, bootstrap, result = rollout(env, model, seed, train=True)
            result['update'] = ppo_update(model, optimizer, trajectory, bootstrap)
            summary['training'].append(result)
            (args.output/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        checkpoint = args.output/'signal_ppo.pt'
        torch.save(dict(model=model.state_dict(), observation_size=env.observation_size,
                        settings=summary['settings']), checkpoint)
        loaded = torch.load(checkpoint, map_location='cpu', weights_only=False)
        evaluation_model = ActorCritic(loaded['observation_size'])
        evaluation_model.load_state_dict(loaded['model'])
        _, _, summary['evaluation'] = rollout(env, evaluation_model, args.eval_seed, train=False)
    summary['checkpoint'] = str(checkpoint)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))
    if not all(row['audit_passed'] and row['update']['parameter_delta'] > 0
               for row in summary['training']) or not summary['evaluation']['audit_passed']:
        raise SystemExit('PPO trial or environment audit failed')


if __name__ == '__main__':
    main()
