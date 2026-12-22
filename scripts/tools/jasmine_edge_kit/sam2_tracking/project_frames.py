"""Unmodified frame preprocessing and mask-to-box functions from the project. See README."""


from collections import OrderedDict
import time


import cv2
import numpy as np
import torch
from PIL import Image

class CausalPNGFrames:
    def __init__(self, paths, image_size, img_mean, img_std):
        self.paths = paths
        self.size = image_size
        self.mean = torch.tensor(img_mean, dtype=torch.float32)[:, None, None]
        self.std = torch.tensor(img_std, dtype=torch.float32)[:, None, None]
        self.cache = OrderedDict()
        self.max_seen = -1
        self.accesses = []
        self.decode_seconds = 0.

    def __len__(self):
        return len(self.paths)

    def __getitem__(self, index):
        assert isinstance(index, int) and 0 <= index < len(self)
        assert index <= self.max_seen+1, ('noncausal future image access', index, self.max_seen)
        self.max_seen = max(self.max_seen, index)
        self.accesses.append(index)
        if index not in self.cache:
            start = time.perf_counter()
            # Exact official synchronous JPEG-loader conversion, accepting PNG.
            with Image.open(self.paths[index]) as image:
                array = np.array(image.convert('RGB').resize((self.size, self.size)))
            assert array.dtype == np.uint8
            tensor = torch.from_numpy(array / 255.0).permute(2, 0, 1).float()
            tensor.sub_(self.mean).div_(self.std)
            self.cache[index] = tensor
            self.decode_seconds += time.perf_counter()-start
            if len(self.cache) > 2:
                self.cache.popitem(last=False)
        return self.cache[index]

def component(mask):
    n, labels, stats, _=cv2.connectedComponentsWithStats(mask.astype(np.uint8),8)
    if n<=1:
        return None,np.zeros_like(mask),dict(components=0,removed_pixels=0)
    keep=np.flatnonzero(stats[1:,cv2.CC_STAT_AREA]>=3)+1
    cleaned=np.isin(labels,keep)
    yy,xx=np.nonzero(cleaned)
    box=([float(xx.min()),float(yy.min()),float(xx.max()+1),float(yy.max()+1)] if len(xx) else None)
    return box,cleaned,dict(components=n-1,retained_components=len(keep),
        selected_pixels=int(cleaned.sum()),removed_pixels=int(mask.sum())-int(cleaned.sum()),
        other_areas=sorted([int(a) for a in stats[1:,cv2.CC_STAT_AREA] if a<3],reverse=True))
