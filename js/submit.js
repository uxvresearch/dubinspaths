// Turns the form on submit.html into an email message. Nothing is sent or
// stored by the website: the message opens in the visitor's email program.
(function () {
  const $ = id => document.getElementById(id);
  const TO = 'awolek@uxvresearch.com';
  const FIELDS = [['notes', 'Message'], ['paper', 'Related paper, method, or page'], ['contact', 'Contact information']];
  const subject = () => 'Dubins Paths Encyclopedia comment: ' + $('notes').value.trim().split('\n')[0].slice(0, 80);
  const body = () => FIELDS.map(([id, label]) => [label, $(id).value.trim()])
    .filter(([, v]) => v).map(([label, v]) => label + ': ' + v).join('\n');

  $('submit-form').addEventListener('submit', e => {
    e.preventDefault();
    location.href = 'mailto:' + TO + '?subject=' + encodeURIComponent(subject()) + '&body=' + encodeURIComponent(body());
    $('status').textContent = 'Your email program should now show a draft. Send it to complete the submission.';
  });
  $('copy').addEventListener('click', () => {
    if (!$('submit-form').reportValidity()) return;
    const text = 'To: ' + TO + '\nSubject: ' + subject() + '\n\n' + body();
    navigator.clipboard.writeText(text).then(
      () => { $('status').textContent = 'Copied. Paste the text into an email to ' + TO + '.'; },
      () => { $('status').textContent = 'Copying failed. Please email ' + TO + ' directly.'; });
  });
})();
