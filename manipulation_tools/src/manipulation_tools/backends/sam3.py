"""Lazy SAM3 image segmentation; called only by the service's GPU worker."""
import base64
import binascii
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import subprocess
import warnings
from dataclasses import replace

from .randomness import seed_randomness
from manipulation_tools.server.worker import ServiceError


def decode_image(encoded):
    from PIL import Image, UnidentifiedImageError

    try:
        raw = base64.b64decode(encoded, validate=True)
        with warnings.catch_warnings():
            warnings.simplefilter('error', Image.DecompressionBombWarning)
            with Image.open(BytesIO(raw)) as image:
                if image.format not in ('PNG', 'JPEG'):
                    raise ValueError('only PNG and JPEG are supported')
                if image.width * image.height > 4_194_304:
                    raise ValueError('image exceeds 4,194,304 pixels')
                # Keep stored pixel orientation so masks and boxes align with input bytes.
                return image.convert('RGB')
    except (ValueError, binascii.Error, OSError, UnidentifiedImageError,
            Image.DecompressionBombError, Image.DecompressionBombWarning) as exc:
        raise ServiceError('malformed_input', f'invalid image: {exc}', 422) from exc


class Sam3Backend:
    def __init__(self, paths, runtime):
        self.paths, self.runtime = paths, runtime
        self.processor = None
        self.versions = {}

    @property
    def ready(self):
        return self.processor is not None

    def initialize(self):
        if self.ready:
            return
        checkpoint = Path(os.environ.get('SAM3_CHECKPOINT',
            str(self.paths.data_dir / 'checkpoints/sam3/sam3.pt'))).expanduser()
        if not checkpoint.is_file():
            raise ServiceError('sam3_unavailable',
                'SAM3 checkpoint missing: run scripts/setup_sam3.py or set SAM3_CHECKPOINT', 503)
        try:
            import torch
            import sam3
            from sam3.model_builder import build_sam3_image_model
            from sam3.model.sam3_image_processor import Sam3Processor
        except ImportError as exc:
            raise ServiceError('sam3_unavailable', 'Install the sam3 extra: ' + str(exc), 503) from exc
        project = Path(__file__).resolve().parents[3]
        source = project / 'ext/sam3'
        manifest = json.loads((project / 'backends.json').read_text())['sam3']
        revision = subprocess.check_output(['git', '-C', str(source), 'rev-parse', 'HEAD'], text=True).strip()
        if revision != manifest['revision'] or not Path(sam3.__file__).resolve().is_relative_to(source):
            raise ServiceError('sam3_unavailable', 'SAM3 source does not match the pinned submodule', 503)
        if not torch.cuda.is_available():
            raise ServiceError('sam3_unavailable', 'SAM3 requires CUDA', 503)
        torch.cuda.set_device(self.runtime.device)
        device = f'cuda:{self.runtime.device}'
        # Upstream's builder only moves weights for the literal device="cuda".
        # set_device above selects the index; the processor accepts indexed devices.
        model = build_sam3_image_model(checkpoint_path=str(checkpoint), load_from_HF=False, device='cuda')
        with checkpoint.open('rb') as stream:
            checkpoint_hash = hashlib.file_digest(stream, 'sha256').hexdigest()
        self.versions = {'sam3': revision, 'sam3_checkpoint_sha256': checkpoint_hash}
        self.processor = Sam3Processor(model, device=device)

    def segment(self, spec):
        return self._segment_prompts(spec, [spec.text])[0]

    def segment_batch(self, spec):
        if spec.images is not None:
            return self._segment_images(spec)
        return {'results': [row | {'index': index}
            for index, row in enumerate(self._segment_prompts(spec, spec.texts))]}

    def _segment_images(self, spec):
        # Decode the entire request before touching GPU state.
        images = [decode_image(encoded) for encoded in spec.images]
        self.initialize()
        seed_randomness(spec.seed)
        import torch
        from torch.nn.functional import interpolate

        processor = self.processor
        pairs = [(i, t) for i in range(len(images)) for t in range(len(spec.texts))]
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
            state = processor.set_image_batch(images)
            backbone = state['backbone_out']
            backbone.update(processor.model.backbone.forward_text(spec.texts, device=processor.device))
            stage = replace(processor.find_stage,
                img_ids=torch.tensor([i for i, _ in pairs], device=processor.device, dtype=torch.long),
                text_ids=torch.tensor([t for _, t in pairs], device=processor.device, dtype=torch.long))
            output = processor.model.forward_grounding(backbone_out=backbone, find_input=stage,
                geometric_prompt=processor.model._get_dummy_prompt(num_prompts=len(pairs)), find_target=None)
            scores = (output['pred_logits'].sigmoid()
                * output['presence_logit_dec'].sigmoid().unsqueeze(1)).squeeze(-1)
            rows = []
            for index, (image_index, text_index) in enumerate(pairs):
                image = images[image_index]
                selected = torch.nonzero(scores[index] > spec.confidence_threshold).flatten()
                selected = selected[scores[index, selected].argsort(descending=True)[:spec.max_objects]]
                boxes = output['pred_boxes'][index, selected]
                center, extent = boxes[..., :2], boxes[..., 2:]
                boxes = torch.cat((center - extent / 2, center + extent / 2), dim=-1)
                boxes = boxes * boxes.new_tensor([image.width, image.height, image.width, image.height])
                masks = output['pred_masks'][index, selected].unsqueeze(1)
                if len(selected):
                    masks = interpolate(masks.float(), (image.height, image.width),
                        mode='bilinear', align_corners=False).sigmoid() > 0.5
                result = {'scores': scores[index, selected], 'boxes': boxes, 'masks': masks}
                rows.append({'index': index, 'image_index': image_index, 'text_index': text_index,
                    'text': spec.texts[text_index], 'width': image.width, 'height': image.height,
                    'box_format': 'xyxy_pixels', 'mask_format': 'png_base64',
                    'objects': self._encode_objects(result, image, spec.max_objects)})
        return {'results': rows}

    def _segment_prompts(self, spec, texts):
        # Validate before model initialization; bad input must not poison the worker.
        image = decode_image(spec.image)
        self.initialize()
        seed_randomness(spec.seed)
        import torch

        rows = []
        with torch.inference_mode(), torch.autocast('cuda', dtype=torch.bfloat16):
            self.processor.confidence_threshold = spec.confidence_threshold
            image_state = self.processor.set_image(image)
            for text in texts:
                # Share image tensors, but isolate mutable prompt/output dictionaries.
                state = dict(image_state)
                if 'backbone_out' in state:
                    state['backbone_out'] = dict(state['backbone_out'])
                result = self.processor.set_text_prompt(prompt=text, state=state)
                rows.append({'width': image.width, 'height': image.height, 'text': text,
                    'box_format': 'xyxy_pixels', 'mask_format': 'png_base64',
                    'objects': self._encode_objects(result, image, spec.max_objects)})
        return rows

    @staticmethod
    def _encode_objects(result, image, max_objects):
        from PIL import Image

        indices = result['scores'].flatten().argsort(descending=True)[:max_objects]
        objects = []
        for index in indices.tolist():
            mask = result['masks'][index].reshape(image.height, image.width).cpu().numpy()
            output = BytesIO()
            Image.fromarray(mask.astype('uint8') * 255).save(output, format='PNG')
            objects.append({'score': float(result['scores'][index].item()),
                'box': result['boxes'][index].float().cpu().tolist(),
                'mask': base64.b64encode(output.getvalue()).decode('ascii')})
        return objects
