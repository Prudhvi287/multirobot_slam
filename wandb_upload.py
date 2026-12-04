"""Upload all result tables, hard-test runs and figures to Weights & Biases.
Usage: pip install wandb && wandb login && python3 wandb_upload.py [entity]   (run from the repo root)
Then open the project page -> Settings -> Privacy -> Public."""
import sys, os, json, glob
import wandb
entity = sys.argv[1] if len(sys.argv) > 1 else None
run = wandb.init(project='mr-slam-bandwidth', entity=entity, name='final-results', job_type='results',
                 config=dict(repo='https://github.com/Prudhvi287/mutlirobot_slam', dataset='GRACO ground-01/04/05, KITTI 08'))
for f in sorted(glob.glob('results/new_tests/*.json')):
    rows = json.load(open(f))
    if isinstance(rows, list) and rows and isinstance(rows[0], dict):
        cols = sorted({k for r in rows for k in r}); t = wandb.Table(columns=cols)
        for r in rows: t.add_data(*[r.get(c) for c in cols])
        run.log({os.path.splitext(os.path.basename(f))[0]: t})
        for r in rows:
            run.log({f"{os.path.basename(f)}/{k}": v for k, v in r.items() if isinstance(v, (int, float)) and v == v})
for f in sorted(glob.glob('results/new_tests/*.txt')):
    run.log({os.path.basename(f): wandb.Html('<pre>' + open(f, errors='replace').read() + '</pre>')})
for f in sorted(glob.glob('figures/*.png'))[:60]:
    run.log({'figures/' + os.path.basename(f): wandb.Image(f)})
art = wandb.Artifact('results', type='results')
for d in ('results', 'figures', 'docs'):
    if os.path.isdir(d): art.add_dir(d, name=d)
run.log_artifact(art)
print('W&B run:', run.url); run.finish()
