# media

Demo footage for the repo homepage.

Two ways to get a video onto the front page:

**Upload to GitHub (recommended for video).** Open `README.md` on github.com,
click the pencil, and drag the `.mp4`/`.mov` into the editor where the
`<!-- VIDEOS GO HERE -->` marker is. GitHub uploads the file and inserts a
URL that renders as an inline player. Limit is 10 MB on free accounts,
100 MB on Pro — so keep clips short, or trim/compress first:

```sh
# trim to 20s starting at 0:05 and shrink to 720p
ffmpeg -ss 5 -t 20 -i raw.mp4 -vf scale=-2:720 -crf 28 axes.mp4
```

**Commit a GIF here.** Always renders, no upload step, but keep it small
(a few MB) — GIFs balloon fast:

```sh
ffmpeg -ss 5 -t 8 -i raw.mp4 -vf "fps=15,scale=640:-1" axes.gif
```

then reference it from the README as `![axes demo](media/axes.gif)`.

Suggested clips: `axes` (the 6DOF showcase), `square` or `circle` over their
marker blocks, `pickplace`, a `follow` docking run, and `dance`.
