"""
Demo 2: DVS Gesture recognition with a convolutional SNN.

IBM DVS128 Gesture dataset — 11 hand gestures recorded at 128x128 with a real
event camera.  This ConvSNN architecture (Conv2D + LIF + MaxPool repeated)
is the direct precursor to the event-based VIO front-end:
the same Conv + LIF + Pool pipeline will be the first RTL block on the FPGA.

Data: tonic will print download instructions on first run (~1.3 GB from IBM).
Expected accuracy: ~85-90% after 20 epochs.
"""

import torch
import torch.nn as nn
import snntorch as snn
from snntorch import surrogate, functional as SF, utils
import tonic
import tonic.transforms as transforms
from torch.utils.data import DataLoader

# ─── Hyper-parameters ────────────────────────────────────────────────────────
NUM_STEPS   = 10
BATCH_SIZE  = 32
BETA        = 0.9
LR          = 1e-3
NUM_EPOCHS  = 20

SENSOR_SIZE = tonic.datasets.DVSGesture.sensor_size   # (128, 128, 2)

# ─── Dataset ─────────────────────────────────────────────────────────────────
transform = transforms.Compose([
    transforms.Denoise(filter_time=10_000),
    transforms.ToFrame(sensor_size=SENSOR_SIZE, n_time_bins=NUM_STEPS),
    # → (10, 2, 128, 128)
])

train_set = tonic.datasets.DVSGesture(save_to='../data', train=True,  transform=transform)
test_set  = tonic.datasets.DVSGesture(save_to='../data', train=False, transform=transform)

train_loader = DataLoader(train_set, batch_size=BATCH_SIZE, shuffle=True)
test_loader  = DataLoader(test_set,  batch_size=BATCH_SIZE, shuffle=False)

# ─── ConvSNN ─────────────────────────────────────────────────────────────────
# Per-timestep datapath (this is what gets mapped to RTL):
#
#   (batch, 2, 128, 128)
#       → Conv(2→12, 5×5)  → (batch, 12, 124, 124)
#       → LIF              (element-wise membrane + threshold)
#       → MaxPool(2)       → (batch, 12, 62, 62)
#       → Conv(12→32, 5×5) → (batch, 32, 58, 58)
#       → LIF
#       → MaxPool(2)       → (batch, 32, 29, 29)
#       → Flatten          → (batch, 26912)
#       → FC(26912→512)    → LIF
#       → FC(512→11)       → LIF  → vote over T steps

spike_grad = surrogate.fast_sigmoid(slope=25)

class ConvSNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv2d(2, 12, kernel_size=5)
        self.lif1  = snn.Leaky(beta=BETA, spike_grad=spike_grad, init_hidden=True)
        self.pool1 = nn.MaxPool2d(2)

        self.conv2 = nn.Conv2d(12, 32, kernel_size=5)
        self.lif2  = snn.Leaky(beta=BETA, spike_grad=spike_grad, init_hidden=True)
        self.pool2 = nn.MaxPool2d(2)

        self.fc1  = nn.Linear(32 * 29 * 29, 512)
        self.lif3 = snn.Leaky(beta=BETA, spike_grad=spike_grad, init_hidden=True)

        self.fc2  = nn.Linear(512, 11)
        self.lif4 = snn.Leaky(beta=BETA, spike_grad=spike_grad, init_hidden=True)

    def forward(self, x):
        # x: (batch, T, 2, 128, 128)
        utils.reset(self)
        spk_rec = []

        for t in range(x.shape[1]):
            x_t = x[:, t]                       # (batch, 2, 128, 128)

            s1 = self.pool1(self.lif1(self.conv1(x_t))[0])   # (batch, 12, 62, 62)
            s2 = self.pool2(self.lif2(self.conv2(s1))[0])     # (batch, 32, 29, 29)
            s3 = self.lif3(self.fc1(s2.flatten(1)))[0]        # (batch, 512)
            s4 = self.lif4(self.fc2(s3))[0]                   # (batch, 11)
            spk_rec.append(s4)

        return torch.stack(spk_rec)  # (T, batch, 11)


# ─── Training ────────────────────────────────────────────────────────────────
device    = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
model     = ConvSNN().to(device)
optimizer = torch.optim.Adam(model.parameters(), lr=LR)
loss_fn   = SF.ce_rate_loss()

print(f"Device: {device}")
print(f"Model parameters: {sum(p.numel() for p in model.parameters()):,}")
print()

best_test_acc = 0.0

for epoch in range(NUM_EPOCHS):
    model.train()
    train_correct = 0

    for data, targets in train_loader:
        data    = data.float().to(device)
        targets = targets.long().to(device)

        spk_out = model(data)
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

    if test_acc > best_test_acc:
        best_test_acc = test_acc
        torch.save(model.state_dict(), '../data/dvs_gesture_best.pt')

    print(f"Epoch {epoch+1:2d}/{NUM_EPOCHS}  "
          f"train={train_acc:.3f}  test={test_acc:.3f}  "
          f"spike_rate={spk_out.mean():.3f}  best={best_test_acc:.3f}")
