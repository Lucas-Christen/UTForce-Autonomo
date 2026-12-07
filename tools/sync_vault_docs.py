#!/usr/bin/env python3
"""Copia as notas do cofre Obsidian para docs/ do repositorio, convertendo links para Markdown padrao.

O cofre continua sendo a fonte: edite la e rode este script de novo para atualizar docs/.
- [[Nota]] / [[Nota|texto]] / [[Nota#Secao|texto]] -> [texto](caminho/relativo/Nota.md#secao)
- ![[imagem.png]] -> ![imagem.png](img/imagem.png) (imagem procurada no cofre e em --attachments)
- dentro de blocos de codigo (ex.: mermaid) os colchetes [[ ]] sao so removidos
Links para notas que nao existem no cofre viram texto simples; links file:/// (pastas locais) viram o caminho em `codigo`.

Uso: python3 tools/sync_vault_docs.py <pasta_do_cofre> [--attachments <pasta_de_anexos>] [--out docs]
"""
import argparse
import os
import re
import shutil
import sys
from urllib.parse import quote

FILE_LINK = re.compile(r'\[([^\]]*)\]\(file://([^)\s]+)\)')
WIKI = re.compile(r'(!?)\[\[([^\]|#]+)(#[^\]|]*)?(?:\|([^\]]*))?\]\]')


def slug(heading: str) -> str:
    """Ancora no estilo do GitHub: minusculas, sem pontuacao, espacos -> hifen."""
    h = heading.strip().lower()
    h = re.sub(r'[^\w\- ]', '', h)
    return h.replace(' ', '-')


def find_file(name, roots):
    for root in roots:
        for dirpath, dirs, files in os.walk(root):
            dirs[:] = [d for d in dirs if not d.startswith('.')]
            if name in files:
                return os.path.join(dirpath, name)
    return None


def convert(text, src_rel, notes, images, out_dir):
    here = os.path.dirname(src_rel)

    def repl(m, in_code):
        bang, target, heading, alias = m.group(1), m.group(2).strip(), m.group(3), m.group(4)
        label = alias or target + (heading or '').replace('#', ' > ')
        if in_code:
            return label
        if bang:
            if target in images:
                rel = os.path.relpath(os.path.join('img', target), here or '.')
                return f'![{target}]({quote(rel)})'
            return f'*(imagem ausente: {target})*'
        dest = notes.get(target) or notes.get(os.path.basename(target))
        if dest is None:
            return label
        rel = os.path.relpath(dest, here or '.')
        anchor = '#' + slug(heading[1:]) if heading else ''
        return f'[{label}]({quote(rel)}{anchor})'

    out, in_code = [], False
    for line in text.split('\n'):
        if line.lstrip().startswith('```'):
            in_code = not in_code
            out.append(line)
            continue
        line = FILE_LINK.sub(lambda m: f'`{m.group(2)}`', line)
        out.append(WIKI.sub(lambda m: repl(m, in_code), line))
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('vault')
    ap.add_argument('--attachments', action='append', default=[])
    ap.add_argument('--out', default='docs')
    a = ap.parse_args()
    vault, out_dir = os.path.abspath(a.vault), a.out
    GENERATED = os.path.join(out_dir, '.vault_sync')   # arquivos gerados (para remover notas apagadas no cofre)

    md = []
    for dirpath, dirs, files in os.walk(vault):
        dirs[:] = sorted(d for d in dirs if not d.startswith('.'))
        md += [os.path.relpath(os.path.join(dirpath, f), vault) for f in sorted(files) if f.endswith('.md')]
    if not md:
        sys.exit(f'nenhuma nota .md em {vault}')
    notes = {os.path.splitext(os.path.basename(p))[0]: p for p in md}

    image_names = set()
    for p in md:
        with open(os.path.join(vault, p), encoding='utf-8') as f:
            image_names.update(m.group(2).strip() for m in WIKI.finditer(f.read()) if m.group(1))
    images = {}
    for name in sorted(image_names):
        path = find_file(name, [vault] + a.attachments)
        if path:
            images[name] = path
        else:
            print(f'aviso: imagem {name} nao encontrada')

    # remove o que a sincronizacao anterior gerou (notas renomeadas/apagadas no cofre)
    if os.path.exists(GENERATED):
        with open(GENERATED, encoding='utf-8') as f:
            for old in f.read().split('\n'):
                if old and os.path.isfile(os.path.join(out_dir, old)):
                    os.remove(os.path.join(out_dir, old))
    written = []
    for p in md:
        with open(os.path.join(vault, p), encoding='utf-8') as f:
            text = convert(f.read(), p, notes, images, out_dir)
        dst = os.path.join(out_dir, p)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, 'w', encoding='utf-8') as f:
            f.write(text)
        written.append(p)
    for name, path in images.items():
        os.makedirs(os.path.join(out_dir, 'img'), exist_ok=True)
        shutil.copy2(path, os.path.join(out_dir, 'img', name))
        written.append(os.path.join('img', name))
    for dirpath, dirs, files in os.walk(out_dir, topdown=False):   # pastas que ficaram vazias
        if dirpath != out_dir and not os.listdir(dirpath):
            os.rmdir(dirpath)
    with open(GENERATED, 'w', encoding='utf-8') as f:
        f.write('\n'.join(written) + '\n')
    print(f'{len(md)} notas e {len(images)} imagens copiadas para {out_dir}/')


if __name__ == '__main__':
    main()
