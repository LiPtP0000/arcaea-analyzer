"""Small interchangeable encoders. None asserts that its eight heads are valid."""
from __future__ import annotations

import torch
from torch import nn
from torch.nn import functional as F

ARCHITECTURES = ('mlp', 'tcn', 'event', 'hybrid')


def masked_pool(x, mask):
    """Time-weighted mean and max; padded values cannot become real rests."""
    valid = mask[:, None, :]
    count = valid.sum(-1).clamp_min(1)
    mean = (x * valid).sum(-1) / count
    maximum = x.masked_fill(~valid, -torch.inf).amax(-1)
    maximum = torch.where(torch.isfinite(maximum), maximum, torch.zeros_like(maximum))
    return torch.cat((mean, maximum), -1)


class TCN(nn.Module):
    def __init__(self, channels, width):
        super().__init__()
        self.project = nn.Conv1d(channels, width, 1)
        self.layers = nn.ModuleList(nn.Conv1d(width, width, 3, dilation=d, padding=d)
                                    for d in (1, 2, 4))
        self.out_dim = width * 4

    def branch(self, x, mask):
        x = self.project(x) * mask[:, None, :]
        for layer in self.layers:
            x = (x + F.gelu(layer(x))) * mask[:, None, :]
        return masked_pool(x, mask)

    def forward(self, batch):
        x, mask = batch['measurements'], batch['measurement_mask']
        fine = self.branch(x, mask)
        # Non-overlapping 1 s bins derived from the 100 ms channels. Padding is
        # excluded from each average and from the coarse time mask.
        extra = (-x.shape[-1]) % 10
        xpad, mpad = F.pad(x * mask[:, None, :], (0, extra)), F.pad(mask, (0, extra))
        valid = mpad.reshape(mask.shape[0], -1, 10).sum(-1)
        coarse = xpad.reshape(x.shape[0], x.shape[1], -1, 10).sum(-1) / valid[:, None, :].clamp_min(1)
        return torch.cat((fine, self.branch(coarse, valid > 0)), -1)


class EventEncoder(nn.Module):
    """Bounded local attention followed by chronological chunk aggregation."""
    def __init__(self, features, width):
        super().__init__()
        self.project = nn.Linear(features, width)
        layer = nn.TransformerEncoderLayer(width, 4, width * 2, dropout=0,
                                           activation='gelu', batch_first=True)
        self.attention = nn.TransformerEncoder(layer, 2, enable_nested_tensor=False)
        self.recurrent = nn.GRU(width * 2, width, batch_first=True)
        self.out_dim = width * 2

    def forward(self, batch):
        x, mask = batch['events'], batch['event_mask']
        batch_size, count, _ = x.shape
        extra = (-count) % 128
        x = F.pad(self.project(x), (0, 0, 0, extra))
        mask = F.pad(mask, (0, extra))
        chunks = x.shape[1] // 128
        x, mask = x.reshape(-1, 128, x.shape[-1]), mask.reshape(-1, 128)
        nonempty = mask.any(-1)
        encoded = torch.zeros_like(x)
        if nonempty.any():
            encoded[nonempty] = self.attention(x[nonempty], src_key_padding_mask=~mask[nonempty])
        pooled = masked_pool(encoded.transpose(1, 2), mask).reshape(batch_size, chunks, -1)
        chunk_mask = mask.any(-1).reshape(batch_size, chunks)
        lengths = chunk_mask.sum(-1).clamp_min(1).cpu()
        packed = nn.utils.rnn.pack_padded_sequence(pooled, lengths, batch_first=True,
                                                   enforce_sorted=False)
        result, _ = self.recurrent(packed)
        result, _ = nn.utils.rnn.pad_packed_sequence(result, batch_first=True,
                                                    total_length=chunks)
        return masked_pool(result.transpose(1, 2), chunk_mask)


class AspectModel(nn.Module):
    def __init__(self, architecture, summary_dim, measurement_dim, event_dim, width=32, dropout=.1):
        super().__init__()
        if architecture not in ARCHITECTURES:
            raise ValueError(f'Unsupported architecture: {architecture}')
        if width % 4:
            raise ValueError('width must be divisible by four')
        self.architecture = architecture
        self.spec = dict(architecture=architecture, summary_dim=summary_dim,
                         measurement_dim=measurement_dim, event_dim=event_dim,
                         width=width, dropout=dropout)
        self.summary = nn.Sequential(nn.Linear(summary_dim, width), nn.GELU(),
                                     nn.Linear(width, width), nn.GELU())
        self.tcn = TCN(measurement_dim, width) if architecture in ('tcn', 'hybrid') else None
        self.event = EventEncoder(event_dim, width) if architecture in ('event', 'hybrid') else None
        dimensions = width + (self.tcn.out_dim if self.tcn else 0) + (self.event.out_dim if self.event else 0)
        # Separate heads allow missing human labels; their semantics still come
        # from the annotation contract, not their position in this tensor.
        self.heads = nn.ModuleList(nn.Sequential(nn.Linear(dimensions, width), nn.GELU(),
                                                nn.Dropout(dropout), nn.Linear(width, 1))
                                   for _ in range(8))

    def forward(self, batch):
        parts = [self.summary(batch['summary'])]
        if self.tcn is not None:
            parts.append(self.tcn(batch))
        if self.event is not None:
            parts.append(self.event(batch))
        representation = torch.cat(parts, -1)
        return F.softplus(torch.cat([head(representation) for head in self.heads], -1))
