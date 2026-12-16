import torch, numpy as np
from torch import nn
class S0(nn.Module):
 def __init__(self):
    super().__init__()
    self.vision=nn.Sequential(nn.Conv2d(4,48,5,3,2),nn.GroupNorm(6,48),nn.SiLU(),nn.Conv2d(48,96,3,2,1),nn.GroupNorm(8,96),nn.SiLU(),nn.Conv2d(96,160,3,2,1),nn.GroupNorm(10,160),nn.SiLU(),nn.AdaptiveAvgPool2d((2,2)),nn.Flatten(),nn.Linear(640,640))
    self.state=nn.Sequential(nn.Linear(39,256),nn.SiLU(),nn.Linear(256,640))
    self.position=nn.Parameter(torch.randn(1,12,640)*.04)
    self.blocks=nn.ModuleList([nn.TransformerEncoderLayer(640,10,2496,.06,'gelu',batch_first=True,norm_first=True) for i in range(5)])
    self.head=nn.Sequential(nn.LayerNorm(640),nn.Linear(640,192),nn.SiLU(),nn.Linear(192,5))
    self.force=nn.Sequential(nn.Linear(6,64),nn.SiLU(),nn.Linear(64,3))
    self.register_buffer('center',torch.zeros(39));self.register_buffer('scale',torch.ones(39))
 def forward(self,rgbd,x):
    rgbd=rgbd.float()/255
    rgb=rgbd[:,:9].reshape(-1,3,3,48,64);z=rgbd[:,9:];zeros=torch.zeros_like(z)
    cams=torch.cat([rgb,torch.stack([z,zeros,zeros],1)],2)
    v=self.vision(cams.flatten(0,1)).reshape(-1,3,640)
    s=self.state(((x-self.center)/self.scale).clamp(-6,6))
    t=torch.cat([v,s],1)+self.position
    for block in self.blocks:t=block(t)
    y=self.head(t[:,-1])
    return torch.cat([y[:,:3]+self.force(x[:,-1,-6:]),y[:,3:]],1)
