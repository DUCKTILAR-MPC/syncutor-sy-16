r"""Uso:  python check_qlinks.py "C:\ruta\real\Q-Links.json"   (o la carpeta que lo contiene; no escribas '...')
Imprime OK si es el Q-Links.json de la V13."""
import json, os, sys
if len(sys.argv) < 2:
    sys.exit('Falta la ruta al Q-Links.json (o a su carpeta).')
p = sys.argv[1]
if os.path.isdir(p):
    p = os.path.join(p, 'Q-Links.json')
if not os.path.isfile(p):
    sys.exit('No existe: ' + p)
d = json.load(open(p, encoding='utf-8'))
for e in d['Screen Mode Q-Links']['map']:
    if e['Tab'] == 1:
        q = e['Q-Links']
        print('Pestana 1: Q13=%s Q9=%s Q5=%s Q1=%s | Q14=%s' % (q['Q-Link 13'], q['Q-Link 9'], q['Q-Link 5'], q['Q-Link 1'], q['Q-Link 14']))
        print('OK (V13)' if (q['Q-Link 14'], q['Q-Link 13'], q['Q-Link 9']) == (24, 20, 22) else 'ANTIGUO: esperado Q14=24, Q13=20, Q9=22')
