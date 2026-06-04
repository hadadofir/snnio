"""
Demo 1: N-MNIST digit classification with a fully-connected SNN.

N-MNIST is the event-camera version of MNIST — a 34x34 DVS sensor recording
hand-moved MNIST digits.  Each sample is a stream of (x, y, t, polarity)
events which tonic bins into T time frames.

This is the minimal "hello world" for SNNs + event data before touching
anything VIO-specific.  Expected result: ~98% test accuracy after 10 epochs.

Data: downloaded automatically via tonic (~180 MB)
"""

import torch
import torch.nn as nn
import snntorch as snn
from snntorch import surrogate, functional as SF, utils
import tonic
import tonic.transforms as transforms
from torch.utils.data import DataLoader

# ─── Hyper-parameters ────────────────────────────────────────────────────────
NUM_STEPS   = 5       # time bins per sample (surprisingly few needed)
BATCH_SIZE  = 128
HIDDEN_DIM  = 1000
BETA        = 0.9     # membrane decay  →  τ_m ≈ 9.5ms for Δt=1ms
V_THRESH    = 1.0
LR          = 5e-4
NUM_EPOCHS  = 10

SENSOR_SIZE = tonic.datasets.NMNIST.sensor_size   # (34, 34, 2)
INPUT_DIM   = SENSOR_SIZE[0] * SENSOR_SIZE[1] * SENSOR_SIZE[2]   # 2312

# ─── Dataset ─────────────────────────────────────────────────────────────────
transform = transforms.Compose([
    transforms.Denoise(filter_time=10_000),           # remove hot pixels
    transforms.ToFrame(sensor_size=SENSOR_SIZE,       # bin events → frames
                       n_time_bins=NUM_STEPS),        # → (T, 2, 34, 34)
])

train_set = tonic.datasets.NMNIST(save_to='../data', train=True,  transform=transform)
test_set  = tonic.datasets.NMNIST(save_to='../data', train=False, transform=transform)

train_loader = DataLoader(train_set, batch_size=BATCH_SIZE, shuffle=True,  num_workers=2)
test_loader  = DataLoader(test_set,  batch_size=BATCH_SIZE, shuffle=False, num_workers=2)

# ─── SNN Model ───────────────────────────────────────────────────────────────
# Architecture: Input(2312) → FC(1000) → LIF → FC(10) → LIF → vote
#
# Hardware analogy for the LIF layer:
#   V[t] = β·V[t-1] + W·S[t]    (accumulate + decay — like an RC integrator)
#   S[t] = 1 if V[t] ≥ V_th     (comparator)
#   V[t] -= V_th · S[t]          (subtract-reset, not zero-reset)

spike_grad = surrogate.fast_sigmoid(slope=25)

class FCSNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.fc1  = nn.Linear(INPUT_DIM, HIDDEN_DIM)
        self.lif1 = snn.Leaky(beta=BETA, threshold=V_THRESH,
                               spike_grad=spike_grad, init_hidden=True)
        self.fc2  = nn.Linear(HIDDEN_DIM, 10)
        self.lif2 = snn.Leaky(beta=BETA, threshold=V_THRESH,
                               spike_grad=spike_grad, init_hidden=True)

    def forward(self, x):
        # x: (batch, T, 2, 34, 34)
        utils.reset(self)               # zero all membrane potentials
        spk_rec = []

        for t in range(x.shape[1]):     # step through time bins
            x_t  = x[:, t].flatten(1)  # (batch, 2312)
            cur1 = self.fc1(x_t)
            spk1, _ = self.lif1(cur1)
            cur2 = self.fc2(spk1)
            spk2, _ = self.lif2(cur2)
            spk_rec.append(spk2)

        return torch.stack(spk_rec)     # (T, batch, 10)


# ─── Training ────────────────────────────────────────────────────────────────
device    = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
model     = FCSNN().to(device)
optimizer = torch.optim.Adam(model.parameters(), lr=LR)
loss_fn   = SF.ce_rate_loss()

print(f"Device: {device}")
print(f"Model parameters: {sum(p.numel() for p in model.parameters()):,}")
print()

for epoch in range(NUM_EPOCHS):
    model.train()
    train_correct = 0

    for data, targets in train_loader:
        data    = data.float().to(device)    # (batch, T, 2, 34, 34)
        targets = targets.long().to(device)

        spk_out = model(data)                # (T, batch, 10)
        loss    = loss_fn(spk_out, targets)

        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
        optimizer.step()

        train_correct += (spk_out.sum(0).argmax(1) == targets).sum().item()

    model.eval()
    test_correct = 0
    with torch.no_grad():
        for data, targets in test_loader:
            data    = data.float().to(device)
            targets = targets.long().to(device)
            spk_out = model(data)
            test_correct += (spk_out.sum(0).argmax(1) == targets).sum().item()

    train_acc = train_correct / len(train_set)
    test_acc  = test_correct  / len(test_set)
    spike_rate = spk_out.mean().item()
    dead_neurons = (spk_out.sum(0) == 0).float().mean().item()

    print(f"Epoch {epoch+1:2d}/{NUM_EPOCHS}  "
          f"train={train_acc:.3f}  test={test_acc:.3f}  "
          f"spike_rate={spike_rate:.3f}  dead={dead_neurons:.1%}")

# Expected: test ~97-98% after 10 epochs, spike_rate ~0.07-0.10
