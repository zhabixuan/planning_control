from pathlib import Path

from PIL import Image, ImageDraw


root = Path(__file__).resolve().parent / "render_final_20p"
files = sorted(root.glob("page-*.png"), key=lambda path: int(path.stem.split("-")[1]))
tile_width, page_height, label_height = 260, 368, 24
tiles = []
for page_number, path in enumerate(files, 1):
    image = Image.open(path).convert("RGB")
    image.thumbnail((tile_width, page_height))
    tile = Image.new("RGB", (tile_width, page_height + label_height), "white")
    tile.paste(image, ((tile_width - image.width) // 2, 0))
    ImageDraw.Draw(tile).text((8, page_height + 4), f"Page {page_number}", fill="black")
    tiles.append(tile)

rows = (len(tiles) + 2) // 3
sheet = Image.new("RGB", (tile_width * 3, (page_height + label_height) * rows), (230, 230, 230))
for index, tile in enumerate(tiles):
    sheet.paste(tile, ((index % 3) * tile_width, (index // 3) * (page_height + label_height)))
sheet.save(root / "contact_sheet.png")
