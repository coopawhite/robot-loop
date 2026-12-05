"""Request one constrained edit, or replay a saved proposal against the controls."""

import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path

import torch
from probe import case, checkpoint, grip

from robot_loop.adapters import net_policy, openai_llm

folder = Path(__file__).parent
log = folder / "api_proposal.json"
model = "gpt-6.2-sol"
instructions = (
    "Choose one scale from 0 to 1 multiplying both supplied output rows and biases to maximize grip. "
    "The first two actions command lateral pick correction in brick coordinates, 10 mm per unit. "
    "Camera error is independent zero-mean Gaussian with 1.3 mm standard deviation per axis. "
    "Reward is 1 for a successful grip. Give your scale and a short rationale."
)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--request", action="store_true")
    args = parser.parse_args()
    torch.set_num_threads(1)
    net = net_policy.load_net(checkpoint)
    learner = net_policy.Learner(net=net, seed=159)
    examples, failures = [], Counter()
    for seed in range(64):
        scene = case(seed)
        action = learner.act(scene[0])
        reward = grip(scene, action)
        examples.append({"obs": scene[0], "action": action, "reward": reward})
        failures[scene[1].name] += 1 - reward
    layer = net.pick[-1]
    payload = json.dumps(
        {
            "examples": examples,
            "failures": failures,
            "weight": layer.weight[:2].tolist(),
            "bias": layer.bias[:2].tolist(),
        }
    )
    digest = hashlib.sha256(payload.encode()).hexdigest()
    if args.request:
        if log.exists():
            raise FileExistsError(log)
        schema = {
            "type": "object",
            "properties": {
                "scale": {"type": "number"},
                "rationale": {"type": "string"},
            },
            "required": ["scale", "rationale"],
            "additionalProperties": False,
        }
        answer = openai_llm.ask(
            openai_llm.client(), model, instructions, payload, schema
        )
        log.write_text(
            json.dumps(
                {
                    "model": model,
                    "payload_sha256": digest,
                    "answer": json.loads(answer),
                },
                indent=2,
            )
        )
    proposal = json.loads(log.read_text())
    if proposal["payload_sha256"] != digest:
        raise ValueError("development data mismatch")
    scale = proposal["answer"]["scale"]
    if not 0 <= scale <= 1:
        raise ValueError("proposal outside bounds")
    with torch.no_grad():
        layer.weight[:2].mul_(scale)
        layer.bias[:2].mul_(scale)
    scores = {}
    for seed in range(10000, 10256):
        scene = case(seed)
        scores[seed] = grip(scene, net.mean(scene[0]))
    print(json.dumps(scores))


if __name__ == "__main__":
    main()
