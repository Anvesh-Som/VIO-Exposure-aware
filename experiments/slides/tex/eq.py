import subprocess
E={'smear':r'L=\big\|\mathbf p^{+}-\mathbf p^{-}\big\|',
'proj':r'\mathbf p^{\pm}=\pi\!\Big(\mathrm{Exp}\Big(-\!\int_{t}^{t\pm\tau/2}\!\!(\boldsymbol\omega-\mathbf b_g)\,ds\Big)\,\pi^{-1}(\mathbf p)\Big)',
'sigma':r'\sigma^2(L)=\sigma_0^2+(aL)^2',
'model':r'\mathbf r_j=\mathbf H_j\,\delta\mathbf x+\mathbf n_j,\qquad \mathbf n_j\sim t_\nu(\mathbf 0,\mathbf I)',
'w':r'w_j=\frac{\nu+m_j}{\nu+\mathbb E\,\|\mathbf r_j-\mathbf H_j\,\delta\mathbf x\|^2}',
'x':r'\delta\mathbf x=\arg\min_{\delta\mathbf x}\;\|\delta\mathbf x\|^2_{\mathbf P^{-1}}+\sum_j w_j\,\|\mathbf r_j-\mathbf H_j\,\delta\mathbf x\|^2',
'sL':r'L','ss':r'\sigma(L)','sw':r'w_j','sx':r'\delta\mathbf x'}
for k,v in E.items():
    open(f'{k}.tex','w').write(r'\documentclass{article}\usepackage{amsmath,amssymb}\usepackage[paperwidth=9in,paperheight=2in,margin=.3in]{geometry}\pagestyle{empty}\begin{document}\noindent$\displaystyle '+v+r'$\end{document}')
    subprocess.run(['pdflatex','-interaction=batchmode',f'{k}.tex'],check=True,stdout=subprocess.DEVNULL);subprocess.run(['pdftocairo','-png','-transp','-singlefile','-r','900',f'{k}.pdf',f'../media/eq_{k}'],check=True)
