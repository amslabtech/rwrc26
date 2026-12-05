"""Waypoint-model inputs of the topomap images, cached on disk.

Decoding a 2880x1860 node image and resizing it to the waypoint model's 96x96 input takes
about 140 ms on parrot and more on the Xavier, so a 700-node route spent about two minutes
here at every start. The preprocessed tensors are identical from run to run, so they are
stored once next to the images (`.wp-cache-<key>.npy`) and loaded in well under a second.

The key covers the image list (name, size, mtime), the transform settings and the
PIL/torchvision versions, so editing or re-recording a map, changing --wp-gamma or
--img-size, or a different image library simply builds a new file.

Prebuild it (e.g. on the Xavier after deploy.sh) so the first run is fast too:
    python3 placenav/topomap_cache.py --topomap-dir <route> --wp-model omnivla_edge --wp-gamma 0.5
"""
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

CACHE_VERSION = 1
CACHE_GLOB = '.wp-cache-*.npy'


def waypoint_image_transform(wp_model, img_size, gamma=1.0):
    """The transform navigate.py applies to camera and topomap images for the waypoint model."""
    from placenav.waypoint_backends import waypoint_transform, with_gamma
    if wp_model in ('vint', 'nomad', 'omnivla_edge'):
        transform = waypoint_transform(img_size)
    else:
        from utils import get_image_transform
        transform = get_image_transform(img_size)
    return with_gamma(transform, gamma)


def cache_key(image_dir, filenames, settings):
    import PIL
    import torchvision
    entries = []
    for name in filenames:
        stat = (Path(image_dir) / name).stat()
        entries.append((name, stat.st_size, stat.st_mtime_ns))
    value = {'version': CACHE_VERSION, 'settings': settings, 'images': entries,
             'pil': PIL.__version__, 'torchvision': torchvision.__version__}
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()[:16]


def cache_path(image_dir, filenames, settings):
    return Path(image_dir) / f'.wp-cache-{cache_key(image_dir, filenames, settings)}.npy'


def _compute(image_dir, filenames, transform, log):
    from utils import read_image
    stack = None
    start = time.monotonic()
    for i, name in enumerate(filenames):
        tensor = transform(read_image(Path(image_dir) / name).astype(np.uint8))
        if stack is None:
            stack = np.empty((len(filenames),) + tuple(tensor.shape), dtype=np.float32)
        stack[i] = tensor.numpy()
        if log and (i + 1) % 100 == 0:
            log('Topomap waypoint inputs: %d/%d images (%.0f s)', i + 1, len(filenames),
                time.monotonic() - start)
    return stack


def _save(path, stack, log):
    """Atomic write; a read-only map directory only costs the next start the same time again."""
    tmp = path.with_name(f'{path.name}.{os.getpid()}.tmp')
    try:
        with open(tmp, 'wb') as stream:
            np.save(stream, stack)
        tmp.replace(path)
    except OSError as error:
        tmp.unlink(missing_ok=True)
        if log:
            log('Could not write the topomap cache %s: %s', path, error)


def load_waypoint_images(image_dir, filenames, transform, settings, use_cache=True, log=None):
    """[1, C, H, W] float tensors of the node images, from the cache when it matches.

    `settings` must describe everything `transform` depends on (model, size, gamma).
    """
    import torch
    if not filenames:
        return []
    path = cache_path(image_dir, filenames, settings) if use_cache else None
    stack = None
    if path is not None and path.is_file():
        try:
            stack = np.load(path)
            if stack.ndim != 4 or stack.shape[0] != len(filenames):
                raise ValueError(f'shape {stack.shape} for {len(filenames)} images')
            if log:
                log('Topomap waypoint inputs loaded from %s', path.name)
        except (OSError, ValueError) as error:
            if log:
                log('Ignoring the topomap cache %s: %s', path, error)
            stack = None
    if stack is None:
        stack = _compute(image_dir, filenames, transform, log)
        if path is not None:
            _save(path, stack, log)
    tensors = torch.from_numpy(stack)
    return [tensors[i:i + 1] for i in range(len(filenames))]


def topomap_filenames(image_dir, suffixes=('png', 'jpg', 'jpeg')):
    names = [p.name for suffix in suffixes for p in Path(image_dir).glob(f'*.{suffix}')]
    return sorted(names, key=lambda name: int(name.split('.')[0]))


def main():
    import argparse
    import sys
    import yaml
    here = Path(__file__).resolve().parent
    sys.path[:0] = [str(here.parent), str(here)]
    parser = argparse.ArgumentParser(description='Build the waypoint-input cache of a topomap.')
    parser.add_argument('--topomap-dir', required=True)
    parser.add_argument('--topomap-base-dir', type=Path, default=here.parent / 'topomaps/images')
    parser.add_argument('--model-config-path', type=Path, default=here.parent / 'config/models.yaml')
    parser.add_argument('--wp-model', default='omnivla_edge')
    parser.add_argument('--wp-gamma', type=float, default=1.0)
    parser.add_argument('--img-size', type=int, nargs=2, default=None)
    args = parser.parse_args()
    with args.model_config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)[args.wp_model]
    img_size = list(args.img_size or config['image_size'])
    image_dir = args.topomap_base_dir / args.topomap_dir
    names = topomap_filenames(image_dir)
    settings = waypoint_cache_settings(args.wp_model, img_size, args.wp_gamma)
    start = time.monotonic()
    load_waypoint_images(image_dir, names, waypoint_image_transform(args.wp_model, img_size, args.wp_gamma),
                         settings, log=lambda message, *values: print(message % values, flush=True))
    print(f'{len(names)} images ready in {time.monotonic() - start:.1f} s: '
          f'{cache_path(image_dir, names, settings)}')


def waypoint_cache_settings(wp_model, img_size, gamma):
    family = 'pil_bicubic' if wp_model in ('vint', 'nomad', 'omnivla_edge') else 'tensor_antialias'
    return {'transform': family, 'img_size': [int(v) for v in img_size], 'gamma': float(gamma)}


if __name__ == '__main__':
    main()
